#include "js8core/engine.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <vector>

using namespace js8core;
using namespace std::chrono_literals;

namespace {
class Rig final : public RigControl {
 public:
  bool start(RigStateHandler handler, RigErrorHandler) override {
    std::lock_guard<std::mutex> lock(mu_);
    callback_ = std::move(handler);
    state_.online = true;
    state_.rx_frequency = 7078000;
    state_.tx_frequency = 7078000;
    state_.mode = Mode::DIG_U;
    callback_(state_);
    return true;
  }
  void stop() override {
    std::lock_guard<std::mutex> lock(mu_);
    stopped_ = true;
  }
  void apply(RigState const& desired, unsigned) override {
    RigStateHandler cb;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (desired.tx_frequency != 7078000 || desired.rx_frequency != 7078000 ||
          desired.mode != Mode::DIG_U) bad_tuning_ = true;
      state_ = desired;
      if (desired.ptt) {
        saw_on_ = true;
        ++keyups_;
      } else {
        saw_off_ = true;
      }
      cb = callback_;
    }
    if (cb) cb(desired);
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (desired.ptt) {
        key_confirmed_ = true;
      } else {
        last_unkey_ = SteadyClock::now();
      }
    }
    cv_.notify_all();
  }
  void request_status(unsigned) override {
    RigStateHandler cb;
    RigState current;
    {
      std::lock_guard<std::mutex> lock(mu_);
      cb = callback_;
      current = state_;
    }
    if (cb) cb(current);
  }
  bool keyed() {
    std::lock_guard<std::mutex> lock(mu_);
    return state_.ptt;
  }
  int keyups() {
    std::lock_guard<std::mutex> lock(mu_);
    return keyups_;
  }
  bool wait_for_key() {
    std::unique_lock<std::mutex> lock(mu_);
    return cv_.wait_for(lock, 2s, [&] { return key_confirmed_; });
  }
  bool wait_for_unkey() {
    std::unique_lock<std::mutex> lock(mu_);
    return cv_.wait_for(lock, 2s, [&] { return last_unkey_ != SteadyTimePoint{}; });
  }
  SteadyTimePoint last_unkey() {
    std::lock_guard<std::mutex> lock(mu_);
    return last_unkey_;
  }
  void set_online(bool online) {
    RigStateHandler cb;
    RigState current;
    {
      std::lock_guard<std::mutex> lock(mu_);
      state_.online = online;
      state_.ptt = false;
      cb = callback_;
      current = state_;
    }
    if (cb) cb(current);
  }
  bool successful() {
    std::lock_guard<std::mutex> lock(mu_);
    return saw_on_ && saw_off_ && !bad_tuning_ && !state_.ptt && stopped_;
  }
 private:
  std::mutex mu_;
  std::condition_variable cv_;
  RigStateHandler callback_;
  RigState state_{};
  bool stopped_ = false;
  bool saw_on_ = false, saw_off_ = false, bad_tuning_ = false;
  int keyups_ = 0;
  bool key_confirmed_ = false;
  SteadyTimePoint last_unkey_{};
};

class Output final : public AudioOutput {
 public:
  bool start(AudioStreamParams const& params, AudioOutputFill fill,
             AudioErrorHandler) override {
    format_ = params.format;
    handler_ = std::move(fill);
    return true;
  }
  void stop() override { handler_ = {}; }
  std::size_t render() {
    std::vector<std::int16_t> samples(4096);
    return render(samples, SteadyClock::now() + 2s);
  }
  std::size_t render(std::span<std::int16_t> samples, SteadyTimePoint playback) {
    AudioOutputBuffer buffer{std::as_writable_bytes(samples), format_, playback};
    return handler_ ? handler_(buffer) : 0;
  }
 private:
  AudioFormat format_{};
  AudioOutputFill handler_;
};

// Start fake playback 50 ms into an Ultra slot, 50 ms before its first symbol.
void align_playback(Js8Engine& engine, SteadyTimePoint playback) {
  auto const steady_now = SteadyClock::now();
  auto const utc = SystemClock::now().time_since_epoch();
  auto const epoch = std::chrono::duration_cast<std::chrono::milliseconds>(
      utc + (playback - steady_now)).count();
  engine.set_time_drift_ms(50 - epoch % 4000);
}

TxFrameRequest ultra_frame() {
  TxFrameRequest request;
  request.frame = "HELLO-WORLD-";
  request.submode = 8;
  request.audio_frequency_hz = 1500;
  return request;
}

bool playback_release(int rate, bool replace, bool multi_frame = false) {
  Rig rig;
  Output output;
  EngineConfig config;
  config.tx_output_rate_hz = rate;
  EngineDependencies deps;
  deps.rig = &rig;
  deps.audio_out = &output;
  auto engine = make_engine(config, {}, deps);
  if (!engine->start()) return false;

  auto const between_frames = multi_frame ? 4s : 0s;
  auto const playback = SteadyClock::now() - 1800ms - between_frames;
  align_playback(*engine, playback);
  if (multi_frame) {
    TxMessageRequest message;
    message.my_call = "K9ZZZ";
    message.text = "K1ABC EN52 RX";  // Two frames with the current fast-data packer.
    message.submode = 8;
    message.force_data = true;
    message.audio_frequency_hz = 1500;
    if (!engine->transmit_message(message)) return false;
  } else if (!engine->transmit_frame(ultra_frame())) {
    return false;
  }
  if (!rig.wait_for_key()) return false;
  auto const buffer_duration = 4s + between_frames;
  std::vector<std::int16_t> audio(buffer_duration.count() * rate);
  if (output.render(audio, playback) != audio.size() * sizeof(audio.front()))
    return false;

  auto const first = std::find_if(audio.begin(), audio.end(), [](auto s) { return s != 0; });
  auto const last = std::find_if(audio.rbegin(), audio.rend(), [](auto s) { return s != 0; });
  if (first == audio.end()) return false;
  auto const start_ms = (first - audio.begin()) * 1000 / rate;
  auto const end_samples = last.base() - audio.begin();
  auto const end_ms = end_samples * 1000 / rate;
  auto const relative_end_ms = end_ms -
      std::chrono::duration_cast<std::chrono::milliseconds>(between_frames).count();
  if (start_ms < 44 || start_ms > 56 || relative_end_ms < 2572 || relative_end_ms > 2584)
    return false;
  auto const end = playback + std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(static_cast<double>(end_samples) / rate));
  if (!engine->is_transmitting() || engine->is_transmitting_audio() ||
      !rig.keyed() || rig.last_unkey() != SteadyTimePoint{}) return false;

  if (replace) {
    if (!engine->start_tune(1500, 0, 0)) return false;
    std::this_thread::sleep_until(end + 60ms);
    if (!engine->is_transmitting() || !rig.keyed() ||
        rig.last_unkey() != SteadyTimePoint{}) return false;
    engine->stop_transmit();
    return rig.wait_for_unkey();
  }

  // No more callbacks: release follows the last sample, not trailing silence.
  if (!rig.wait_for_unkey()) return false;
  return !engine->is_transmitting() && rig.last_unkey() >= end &&
         rig.last_unkey() < playback + buffer_duration && rig.keyups() == 1;
}

bool late_ptt(bool confirm_in_time_for_retry) {
  Rig rig;
  Output output;
  EngineConfig config;
  config.tx_output_rate_hz = 12000;
  EngineDependencies deps;
  deps.rig = &rig;
  deps.audio_out = &output;
  std::string error;
  EngineCallbacks callbacks;
  callbacks.on_error = [&](std::string_view message) { error = message; };
  auto engine = make_engine(config, callbacks, deps);
  if (!engine->start()) return false;

  auto const playback = SteadyClock::now();
  align_playback(*engine, playback);
  engine->set_tx_ready(false);
  if (!engine->transmit_frame(ultra_frame()) || !rig.wait_for_key()) return false;

  std::vector<std::int16_t> block(1200);
  auto nonzero = [&] {
    return std::any_of(block.begin(), block.end(), [](auto s) { return s != 0; });
  };
  if (!output.render(block, playback) || nonzero()) return false;
  engine->set_tx_ready(confirm_in_time_for_retry);
  for (auto elapsed = 100ms; elapsed < 4s; elapsed += 100ms) {
    if (!output.render(block, playback + elapsed) || nonzero()) return false;
  }
  if (!output.render(block, playback + 4s)) return false;
  if (!confirm_in_time_for_retry) {
    return !nonzero() && !engine->is_transmitting() && rig.wait_for_unkey() &&
           error == "TX aborted: PTT missed two frame start deadlines";
  }
  if (!nonzero()) return false;

  engine->set_tx_ready(false);
  if (!output.render(block, playback + 4100ms) || nonzero() ||
      engine->is_transmitting() || !rig.wait_for_unkey()) return false;
  return error == "TX aborted: PTT readiness lost during frame";
}

}  // namespace

int main() {
  Rig rig;
  Output output;
  EngineConfig config;
  config.tx_output_rate_hz = 48000;
  EngineDependencies deps;
  deps.rig = &rig;
  deps.audio_out = &output;
  auto engine = make_engine(config, {}, deps);
  if (!engine->start()) return 1;
  TxFrameRequest request;
  request.frame = "HELLO-WORLD-";
  request.audio_frequency_hz = 1500;
  if (!engine->transmit_frame(request)) return 2;
  for (int i = 0; i < 1000 && !rig.keyed(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  if (!rig.keyed() || output.render() != 8192) return 3;
  // Disconnect while a PTT request is live, then reconnect. A subsequent
  // transmission must enqueue a fresh PTT-on command (not trust the old
  // ptt_requested_ cached flag).
  rig.set_online(false);
  engine->stop_transmit();
  rig.set_online(true);
  if (!engine->transmit_frame(request)) return 4;
  for (int i = 0; i < 1000 && rig.keyups() < 2; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  if (rig.keyups() < 2 || !rig.keyed()) {
    std::puts("FAIL: PTT was not re-keyed after disconnect/reconnect");
    return 5;
  }
  engine->stop_transmit();
  engine->stop();
  if (!rig.successful()) return 6;
  if (!playback_release(48000, false) || !playback_release(44100, false) ||
      !playback_release(44100, true) || !playback_release(44100, false, true)) {
    std::puts("FAIL: playback-timed PTT release");
    return 7;
  }
  if (!late_ptt(true) || !late_ptt(false)) {
    std::puts("FAIL: late or lost PTT readiness");
    return 8;
  }
  std::puts("PASS: rig PTT playback release, readiness, and reconnect");
  return 0;
}
