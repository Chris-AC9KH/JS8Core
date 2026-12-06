#include "js8core/decoder.hpp"
#include "js8core/engine.hpp"
#include "js8core/protocol/costas.hpp"
#include "js8core/protocol/submode.hpp"
#include "src/decoder/ldpc.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
#include <string_view>

namespace {

using namespace js8core;
using namespace js8core::decoder;

void require(bool condition, std::string_view what) {
  if (condition) return;
  std::fprintf(stderr, "FAIL ldpc_damping_test: %.*s\n",
               static_cast<int>(what.size()), what.data());
  std::exit(1);
}

std::array<float, 174> encode_llrs(char const* text, int type, float amplitude) {
  auto const& costas = protocol::costas(protocol::CostasType::Original);
  std::array<int, 79> tones{};
  legacy_encode(type, costas, text, tones.data());
  std::array<float, 174> llr{};
  for (std::size_t symbol = 0; symbol < 58; ++symbol) {
    int const tone = tones[symbol + (symbol < 29 ? 7 : 14)];
    for (int bit = 0; bit < 3; ++bit) {
      llr[3 * symbol + static_cast<std::size_t>(bit)] =
          (tone & (4 >> bit)) != 0 ? amplitude : -amplitude;
    }
  }
  return llr;
}

std::array<int, 79> encode_tones(char const* text, int type) {
  auto const& costas = protocol::costas(protocol::CostasType::Original);
  std::array<int, 79> tones{};
  legacy_encode(type, costas, text, tones.data());
  return tones;
}

void corrupt_crc_tones(std::array<int, 79>& tones) {
  std::array<std::int8_t, 87> payload{};
  for (std::size_t bit = 0; bit < payload.size(); ++bit) {
    payload[bit] = (tones[43 + bit / 3] >> (2 - bit % 3)) & 1;
  }
  payload.back() ^= 1;
  tones[43 + payload.size() / 3 - 1] ^= 1;
  for (std::size_t symbol = 0; symbol < 29; ++symbol) {
    int tone = 0;
    for (int bit = 0; bit < 3; ++bit) {
      bool parity = false;
      for (std::size_t column = 0; column < payload.size(); ++column) {
        parity ^= parity_bit(3 * symbol + bit, column) && payload[column];
      }
      tone = 2 * tone + (parity ? 1 : 0);
    }
    tones[7 + symbol] = tone;
  }
}

void test_invalid_damping() {
  auto const llr = encode_llrs("0123456789AB", 4, 4.0f);
  std::array<std::int8_t, 87> payload{};
  std::array<std::int8_t, 174> codeword{};
  BpDiagnostics diag;

  float const invalids[] = {
      -0.01f,
      -1.0f,
      1.0f,
      1.5f,
      std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(),
      -std::numeric_limits<float>::infinity(),
  };
  for (float alpha : invalids) {
    require(!valid_ldpc_damping(alpha), "invalid alpha rejected by validator");
    int const rc = belief_propagation(llr, payload, codeword, 60, true, nullptr,
                                      nullptr, nullptr, nullptr, alpha, &diag);
    require(rc == -1 && diag.stop_reason == BpDiagnostics::StopReason::InvalidDamping,
            "belief_propagation rejects invalid damping");
  }

  require(valid_ldpc_damping(0.0f) && valid_ldpc_damping(0.1f) &&
              valid_ldpc_damping(0.5f) && valid_ldpc_damping(0.999f),
          "valid alpha accepted");

  DecodeState state;
  state.samples.assign(static_cast<std::size_t>(kJs8NtMax * kJs8RxSampleRate), 0);
  state.params.nsubmodes = 1;
  state.params.kszA = 15 * kJs8RxSampleRate;
  state.params.nfa = 200;
  state.params.nfb = 2500;
  state.params.ldpc_damping = 1.0f;
  require(legacy_decode(state, {}) == 0, "legacy_decode rejects invalid damping");
  state.params.ldpc_damping = std::numeric_limits<float>::quiet_NaN();
  require(legacy_decode(state, {}) == 0, "legacy_decode rejects NaN damping");
}

void test_disabled_equivalence_and_first_iteration() {
  auto const clean = encode_llrs("HELLO-WORLD-", 0, 5.0f);
  std::mt19937 rng(42);
  std::normal_distribution<float> noise(0.0f, 2.2f);
  std::array<float, 174> noisy = clean;
  for (float& v : noisy) v += noise(rng);

  std::array<std::int8_t, 87> p0{}, p_def{};
  std::array<std::int8_t, 174> c0{}, c_def{};
  BpDiagnostics d0{}, d_def{};
  int it0 = -1, it_def = -1;
  int const r_def = belief_propagation(noisy, p_def, c_def, 60, true, nullptr,
                                       nullptr, nullptr, &it_def);
  int const r0 = belief_propagation(noisy, p0, c0, 60, true, nullptr,
                                    nullptr, nullptr, &it0, 0.0f, &d0);
  require(r_def == r0 && it_def == it0 && p_def == p0 && c_def == c0,
          "damping=0.0 matches default undamped BP");

  // First-iteration initialization: clean codeword converges at iteration 0
  // before any damped variable-to-check update is needed, for any valid alpha.
  for (float alpha : {0.0f, 0.1f, 0.5f, 0.9f}) {
    std::array<std::int8_t, 87> payload{};
    std::array<std::int8_t, 174> codeword{};
    BpDiagnostics diag{};
    int const rc = belief_propagation(clean, payload, codeword, 60, true, nullptr,
                                      nullptr, nullptr, nullptr, alpha, &diag);
    require(rc == 0 && diag.iterations == 0 &&
                diag.stop_reason == BpDiagnostics::StopReason::Converged &&
                crc_ok(payload) && decode_message(payload) == "HELLO-WORLD-",
            "clean codeword converges at iteration 0 regardless of damping");
  }

  // With 1 bit flipped, iteration 0 has failed checks, and iteration 1 uses
  // the undamped iteration-0 variable-to-check messages. Verify convergence
  // at iteration 1 is unaffected by alpha because damping only blends for
  // iteration >= 1.
  auto one_flip = clean;
  one_flip[0] = -one_flip[0];
  std::array<std::int8_t, 87> p_flip0{}, p_flip5{};
  std::array<std::int8_t, 174> c_flip0{}, c_flip5{};
  BpDiagnostics d_flip0{}, d_flip5{};
  int const r_flip0 = belief_propagation(one_flip, p_flip0, c_flip0, 60, true,
                                         nullptr, nullptr, nullptr, nullptr, 0.0f, &d_flip0);
  int const r_flip5 = belief_propagation(one_flip, p_flip5, c_flip5, 60, true,
                                         nullptr, nullptr, nullptr, nullptr, 0.5f, &d_flip5);
  require(r_flip0 == 1 && r_flip5 == 1 && d_flip0.iterations == 1 && d_flip5.iterations == 1 &&
              p_flip0 == p_flip5 && c_flip0 == c_flip5,
          "iteration 0 initializes variable-to-check messages without damping");
}

void test_numerical_stability_and_extremes() {
  auto const clean = encode_llrs("0123456789AB", 4, 1.0e6f);
  std::array<std::int8_t, 87> payload{};
  std::array<std::int8_t, 174> codeword{};
  BpDiagnostics diag{};

  require(belief_propagation(clean, payload, codeword, 60, true, nullptr,
                             nullptr, nullptr, nullptr, 0.2f, &diag) == 0 &&
              crc_ok(payload),
          "saturated valid LLR with damping");

  auto corrupted = clean;
  corrupted[0] = -corrupted[0];
  int const rc_corrupt = belief_propagation(corrupted, payload, codeword, 60, true,
                                            nullptr, nullptr, nullptr, nullptr, 0.2f, &diag);
  require(rc_corrupt >= -1 && rc_corrupt <= 174 &&
              std::isfinite(diag.max_message_magnitude),
          "saturated corrupted LLR remains finite with damping");

  // Opposite-signed infinities must not produce NaN.
  auto inf_llr = encode_llrs("0123456789AB", 4, std::numeric_limits<float>::infinity());
  for (int i = 0; i < 30; ++i) inf_llr[static_cast<std::size_t>(i)] = -inf_llr[static_cast<std::size_t>(i)];
  int const rc_inf = belief_propagation(inf_llr, payload, codeword, 60, true,
                                        nullptr, nullptr, nullptr, nullptr, 0.3f, &diag);
  require(rc_inf == -1 && std::isfinite(diag.max_message_magnitude),
          "infinite LLRs do not produce NaN under damping");

  // All-zero erasure input.
  std::array<float, 174> zeros{};
  require(belief_propagation(zeros, payload, codeword, 60, true, nullptr,
                             nullptr, nullptr, nullptr, 0.2f, &diag) == 0,
          "all-zero LLR converges to all-zero codeword");
  require(!crc_ok(payload), "all-zero codeword rejected by CRC");
}

void test_crc_rejection_and_noise_only() {
  auto tones = encode_tones("0123456789AB", 4);
  corrupt_crc_tones(tones);
  std::array<float, 174> bad_crc{};
  for (std::size_t symbol = 0; symbol < 58; ++symbol) {
    int const tone = tones[symbol + (symbol < 29 ? 7 : 14)];
    for (int bit = 0; bit < 3; ++bit) {
      bad_crc[3 * symbol + static_cast<std::size_t>(bit)] =
          (tone & (4 >> bit)) != 0 ? 6.0f : -6.0f;
    }
  }
  std::array<std::int8_t, 87> payload{};
  std::array<std::int8_t, 174> codeword{};
  require(belief_propagation(bad_crc, payload, codeword, 60, true, nullptr,
                             nullptr, nullptr, nullptr, 0.1f) == 0 &&
              !crc_ok(payload),
          "damped BP still rejects corrupted CRC");

  // Noise-only LLR trials must not produce CRC-valid decodes.
  std::mt19937 rng(0x12345u);
  std::normal_distribution<float> dist(0.0f, 2.0f);
  int false_crc = 0;
  for (int trial = 0; trial < 200; ++trial) {
    std::array<float, 174> noise_llr{};
    for (float& v : noise_llr) v = dist(rng);
    if (belief_propagation(noise_llr, payload, codeword, 60, true, nullptr,
                           nullptr, nullptr, nullptr, 0.1f) >= 0 &&
        crc_ok(payload)) {
      ++false_crc;
    }
  }
  require(false_crc == 0, "noise-only LLR trials produce zero CRC-valid decodes");
}

void test_no_state_leakage_and_cancellation() {
  auto const& costas = protocol::costas(protocol::CostasType::Original);
  std::array<int, 79> tones{};
  legacy_encode(4, costas, "0123456789AB", tones.data());

  FrameToneScores ambiguous{};
  std::uint32_t seed = 2;
  auto next = [&] { return (seed = seed * 1664525u + 1013904223u) >> 16; };
  for (std::size_t symbol = 0; symbol < 58; ++symbol) {
    int const tone = tones[symbol + (symbol < 29 ? 7 : 14)];
    ambiguous[symbol].fill(-8);
    ambiguous[symbol][tone] = 0;
    if (next() % 100 < 67) {
      constexpr std::array masks{3, 5, 6, 7};
      double const alt = next() % 2 ? 0.1 : -0.1;
      ambiguous[symbol][tone ^ masks[next() % masks.size()]] = alt;
    }
  }

  std::array<std::int8_t, 87> payload{};
  std::array<std::int8_t, 174> codeword{};
  int it = 0;
  int const err_damped = belief_propagation({}, payload, codeword, 60, true,
      nullptr, nullptr, &ambiguous, &it, 0.1f);
  require(err_damped >= 0 && crc_ok(payload) && decode_message(payload) == "0123456789AB",
          "iterative demapping compatible with damping=0.1");
  auto const p_expected = payload;
  auto const c_expected = codeword;

  DecodeControl cancel_ctrl;
  int checks = 0;
  cancel_ctrl.cancel_requested = [&] { return ++checks > 4; };
  BpDiagnostics diag{};
  require(belief_propagation({}, payload, codeword, 60, true, nullptr, &cancel_ctrl,
                             &ambiguous, nullptr, 0.1f, &diag) == -1 &&
              diag.stop_reason == BpDiagnostics::StopReason::Canceled,
          "damped iterative BP respects cancellation");

  DecodeControl budget_ctrl;
  int probes = 0;
  budget_ctrl.optional_allowed = [&] { return ++probes <= 4; };
  require(belief_propagation({}, payload, codeword, 60, true, nullptr, &budget_ctrl,
                             &ambiguous, nullptr, 0.1f, &diag) == -1 &&
              diag.stop_reason == BpDiagnostics::StopReason::Canceled,
          "damped iterative BP respects optional budget exhaustion");

  // Run a different frame with damping=0.4, then verify a fresh run on
  // `ambiguous` matches the original reference output identically.
  auto const other = encode_llrs("TEST-FRAME-1", 0, 2.5f);
  belief_propagation(other, payload, codeword, 60, true, nullptr, nullptr, nullptr, nullptr, 0.4f);

  std::array<std::int8_t, 87> p_after{};
  std::array<std::int8_t, 174> c_after{};
  int it_after = 0;
  int const err_after = belief_propagation({}, p_after, c_after, 60, true,
      nullptr, nullptr, &ambiguous, &it_after, 0.1f);
  require(err_after == err_damped && it_after == it && p_after == p_expected && c_after == c_expected,
          "no state leakage across repeated/interrupted invocations");
}

void test_damping_recovery_fixture() {
  // Deterministic fixture where undamped BP oscillates/fails, while damped BP
  // (alpha = 0.1) converges to the true codeword with valid CRC.
  auto llr = encode_llrs("0123456789AB", 4, 2.6f);
  // Use the engine's raw integers so this fixture does not depend on the
  // standard library's implementation of normal_distribution.
  std::mt19937 rng(1149);
  for (float& value : llr) {
    int sum = 0;
    for (int i = 0; i < 12; ++i) sum += static_cast<int>(rng() >> 16);
    value += (sum - 393210) * (1.95f / 65536.0f);
  }
  std::array<std::int8_t, 87> payload{};
  std::array<std::int8_t, 174> codeword{};
  BpDiagnostics diag;
  require(belief_propagation(llr, payload, codeword, 1, true, nullptr, nullptr,
                             nullptr, nullptr, 0.25f, &diag) == -1,
          "two-update damping fixture does not converge yet");
  // The mean includes the raw first update and the 25%/75% blend on the
  // second update, over all edges in both updates.
  require(std::abs(diag.mean_message_magnitude - 2.848481f) < 1.0e-5f,
          "second update blends the previous and computed edge messages");
  require(belief_propagation(llr, payload, codeword) == -1, "undamped recovery fixture stalls");
  int const damped = belief_propagation(llr, payload, codeword, 60, true,
                                        nullptr, nullptr, nullptr, nullptr, 0.1f);
  require(damped >= 0 && crc_ok(payload) && decode_message(payload) == "0123456789AB",
          "damping recovers the correct frame from the same evidence");
}

void test_engine_config_defaults() {
  EngineConfig cfg;
  require(cfg.ldpc_damping == 0.3f, "EngineConfig::ldpc_damping defaults to 0.3");
  DecodeParams params;
  require(params.ldpc_damping == 0.3f, "DecodeParams::ldpc_damping defaults to 0.3");
}

}  // namespace

int main() {
  test_invalid_damping();
  test_disabled_equivalence_and_first_iteration();
  test_numerical_stability_and_extremes();
  test_crc_rejection_and_noise_only();
  test_no_state_leakage_and_cancellation();
  test_damping_recovery_fixture();
  test_engine_config_defaults();
  std::puts("PASS ldpc_damping_test");
  return 0;
}
