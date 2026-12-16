/**
 * This file is part of jsc, extracted from JS8Call.
 *
 * Copyright (C) 2018 Jordan Sherer <kn4crd@gmail.com>
 * Extracted for standalone tooling in 2026.
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License. See LICENSE for details.
 **/

#include "js8core/protocol/jsc.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numeric>
#include <string_view>
#include <string>
#include <vector>

#include "jsc_data.hpp"

// The JSC codec maps short text fragments to variable-length bit codes. Every
// code is a sequence of 4-bit "continuation" groups followed by one 5-bit
// terminal group. The terminal group holds the low three bits of the symbol
// index plus a flag that marks a following inter-word space.
//
// The indexed word corpus in jsc_map.cpp.inc is the canonical on-air JSC
// dictionary. The lookup index is derived at runtime from that corpus;
// no copied sorted lookup table or prefix index is required.

namespace js8core::protocol::jsc {
namespace {

constexpr std::uint32_t kGroupBits = 4;
constexpr std::uint32_t kTerminalValues = 7;  // indices below this end a code
constexpr std::uint32_t kContinuationValues = (1u << kGroupBits) - kTerminalValues;
constexpr std::uint32_t kMaxContinuationGroups = 7;

Codeword to_bits(std::uint32_t value, unsigned width) {
  Codeword bits(width, false);
  for (unsigned i = 0; i < width; ++i) {
    bits[width - 1 - i] = (value >> i) & 1u;
  }
  return bits;
}

void append(Codeword& dst, Codeword const& src) {
  dst.insert(dst.end(), src.begin(), src.end());
}

// base[k] is the first symbol index whose code has k continuation groups.
std::uint32_t group_base(std::uint32_t k) {
  std::uint32_t base = 0;
  std::uint32_t span = kTerminalValues;
  for (std::uint32_t i = 0; i < k; ++i) {
    base += span;
    span *= kContinuationValues;
  }
  return base;
}

Codeword build_code(std::uint32_t index, bool trailing_space) {
  // Continuation groups are emitted least-significant first, then reversed so
  // the most-significant group leads the code.
  Codeword continuation;
  std::uint32_t rest = index / kTerminalValues;
  while (rest > 0) {
    --rest;
    append(continuation, to_bits(rest % kContinuationValues + kTerminalValues,
                                 kGroupBits));
    rest /= kContinuationValues;
  }

  Codeword code;
  for (std::size_t i = continuation.size(); i >= kGroupBits; i -= kGroupBits) {
    code.insert(code.end(), continuation.begin() + (i - kGroupBits),
                continuation.begin() + i);
  }

  std::uint32_t terminal =
      (index % kTerminalValues) * 2u + (trailing_space ? 1u : 0u);
  append(code, to_bits(terminal, kGroupBits + 1));
  return code;
}

// Parses the 4/5-bit stream into symbol groups and records which groups carry
// an inter-word separator flag.
struct Parsed {
  std::vector<std::uint32_t> groups;
  std::vector<std::size_t> separators;
};

Parsed parse_groups(Codeword const& bits) {
  Parsed parsed;
  std::size_t pos = 0;
  while (pos + kGroupBits <= bits.size()) {
    std::uint32_t group = 0;
    for (std::uint32_t i = 0; i < kGroupBits; ++i) {
      group = (group << 1) | (bits[pos + i] ? 1u : 0u);
    }
    parsed.groups.push_back(group);
    pos += kGroupBits;

    if (group < kTerminalValues) {
      if (pos < bits.size() && bits[pos]) {
        parsed.separators.push_back(parsed.groups.size() - 1);
      }
      ++pos;  // separator flag bit, present even when zero
    }
  }
  return parsed;
}

}  // namespace

Codeword codeword(std::uint32_t index, bool separate, std::uint32_t /*bytesize*/,
                  std::uint32_t /*s*/, std::uint32_t /*c*/) {
  return build_code(index, separate);
}

std::vector<CodewordPair> compress(std::string const& text) {
  std::vector<CodewordPair> encoded;

  std::size_t word_start = 0;
  while (true) {
    const std::size_t space = text.find(' ', word_start);
    const std::size_t word_end =
        (space == std::string::npos) ? text.size() : space;
    const bool last_word = (word_end == text.size());

    std::string word = text.substr(word_start, word_end - word_start);
    bool literal_space = false;
    if (word.empty() && !last_word) {
      // A run of spaces is encoded as a standalone space symbol.
      word = " ";
      literal_space = true;
    }

    while (!word.empty()) {
      bool found = false;
      const std::uint32_t index = lookup(word, &found);
      if (!found) break;

      const std::size_t length = jsc_word(index).size();
      word.erase(0, length);

      const bool completes_word = word.empty();
      const bool add_space =
          completes_word && !literal_space && !last_word;

      encoded.emplace_back(
          build_code(index, add_space),
          static_cast<std::uint32_t>(length + (add_space ? 1 : 0)));
    }

    if (last_word) break;
    word_start = word_end + 1;
  }

  return encoded;
}

std::string decompress(Codeword const& bits) {
  const Parsed parsed = parse_groups(bits);
  auto const& groups = parsed.groups;

  std::string text;
  std::size_t next_separator = 0;
  std::size_t pos = 0;

  while (pos < groups.size()) {
    std::uint32_t continuation = 0;
    std::uint32_t count = 0;

    while (pos + count < groups.size() &&
           groups[pos + count] >= kTerminalValues) {
      if (count >= kMaxContinuationGroups) return {};
      continuation =
          continuation * kContinuationValues +
          (groups[pos + count] - kTerminalValues);
      if (continuation >= JSC_SIZE) return {};
      ++count;
    }

    if (pos + count >= groups.size()) return {};

    const std::uint64_t index =
        static_cast<std::uint64_t>(continuation) * kTerminalValues +
        groups[pos + count] + group_base(count);
    if (index >= JSC_SIZE) break;

    text.append(jsc_word(static_cast<std::uint32_t>(index)));

    if (next_separator < parsed.separators.size() &&
        parsed.separators[next_separator] == pos + count) {
      text.push_back(' ');
      ++next_separator;
    }

    pos += count + 1;
  }

  return text;
}

namespace {

constexpr std::uint32_t kTokLowerLock = 0;  // 5-bit: persistent lowercase
constexpr std::uint32_t kTokUpperLock = 1;  // 5-bit: persistent uppercase (default)
constexpr std::uint32_t kTokTitleNext = 2;  // 5-bit: Title-case next token only
constexpr std::uint32_t kMixedCaseOffset = 3;

enum class TokenCase { Upper, Lower, Title, Mixed };

bool is_lower_alpha(char c) { return c >= 'a' && c <= 'z'; }
bool is_upper_alpha(char c) { return c >= 'A' && c <= 'Z'; }
bool is_alpha(char c) { return is_lower_alpha(c) || is_upper_alpha(c); }

char to_upper_ascii(char c) {
  return is_lower_alpha(c) ? static_cast<char>(c - ('a' - 'A')) : c;
}
char to_lower_ascii(char c) {
  return is_upper_alpha(c) ? static_cast<char>(c + ('a' - 'A')) : c;
}

std::string to_upper_str(std::string_view s) {
  std::string out(s);
  for (char& c : out) c = to_upper_ascii(c);
  return out;
}

// Classifies a token that has at least one ASCII letter.
TokenCase classify_case(std::string_view s) {
  bool has_upper = false;
  bool has_lower = false;
  bool first_alpha_seen = false;
  bool first_is_upper = false;
  bool rest_has_upper = false;

  for (char c : s) {
    if (!is_alpha(c)) continue;
    if (!first_alpha_seen) {
      first_alpha_seen = true;
      first_is_upper = is_upper_alpha(c);
    } else if (is_upper_alpha(c)) {
      rest_has_upper = true;
    }
    if (is_upper_alpha(c)) has_upper = true;
    if (is_lower_alpha(c)) has_lower = true;
  }

  if (!has_lower) return TokenCase::Upper;
  if (!has_upper) return TokenCase::Lower;
  if (first_is_upper && !rest_has_upper) return TokenCase::Title;
  return TokenCase::Mixed;
}

// Splits CamelCase / irregular mixed-case chunks at lower->upper boundaries
// (e.g. "iPhone" -> "i" + "Phone", "JS8Call" -> "JS8" + "Call").
std::vector<std::string> split_mixed_case(std::string_view word) {
  std::vector<std::string> parts;
  std::size_t start = 0;
  for (std::size_t i = 1; i < word.size(); ++i) {
    if (is_upper_alpha(word[i]) && !is_upper_alpha(word[i - 1])) {
      parts.emplace_back(word.substr(start, i - start));
      start = i;
    }
  }
  parts.emplace_back(word.substr(start));
  return parts;
}

}  // namespace

std::vector<CodewordPair> compress_mixed_case(std::string const& text) {
  std::vector<CodewordPair> encoded;
  bool locked_lower = false;  // Frame starts in Uppercase Lock

  std::size_t word_start = 0;
  while (true) {
    const std::size_t space = text.find(' ', word_start);
    const std::size_t word_end =
        (space == std::string::npos) ? text.size() : space;
    const bool last_word = (word_end == text.size());

    std::string raw_word = text.substr(word_start, word_end - word_start);
    bool literal_space = false;
    if (raw_word.empty() && !last_word) {
      raw_word = " ";
      literal_space = true;
    }

    // Break CamelCase words on case boundaries so longest-prefix dictionary
    // lookup doesn't merge an uppercase letter with trailing lowercase letters.
    std::vector<std::string> segments =
        (classify_case(raw_word) == TokenCase::Mixed)
            ? split_mixed_case(raw_word)
            : std::vector<std::string>{raw_word};

    for (std::size_t seg_idx = 0; seg_idx < segments.size(); ++seg_idx) {
      std::string seg = segments[seg_idx];
      const bool last_segment = (seg_idx + 1 == segments.size());

      while (!seg.empty()) {
        std::string upper_query = to_upper_str(seg);
        bool found = false;
        const std::uint32_t dict_index = lookup(upper_query, &found);
        if (!found) return {};  // Unencodable character; fall back to raw UTF-8

        const std::size_t length = jsc_word(dict_index).size();
        std::string_view matched_orig(seg.data(), length);

        bool has_alpha = false;
        for (char c : matched_orig) {
          if (is_alpha(c)) {
            has_alpha = true;
            break;
          }
        }

        if (has_alpha) {
          TokenCase tc = classify_case(matched_orig);
          if (tc == TokenCase::Lower) {
            if (!locked_lower) {
              encoded.emplace_back(build_code(kTokLowerLock, false), 0);
              locked_lower = true;
            }
          } else if (tc == TokenCase::Upper) {
            if (locked_lower) {
              encoded.emplace_back(build_code(kTokUpperLock, false), 0);
              locked_lower = false;
            }
          } else if (tc == TokenCase::Title) {
            // Single-letter capitalized token ("I", "A") is just Upper.
            std::size_t alpha_count = 0;
            for (char c : matched_orig)
              if (is_alpha(c)) ++alpha_count;
            if (alpha_count == 1) {
              if (locked_lower) {
                encoded.emplace_back(build_code(kTokUpperLock, false), 0);
                locked_lower = false;
              }
            } else {
              encoded.emplace_back(build_code(kTokTitleNext, false), 0);
            }
          }
        }

        seg.erase(0, length);
        const bool completes_word = last_segment && seg.empty();
        const bool add_space =
            completes_word && !literal_space && !last_word;

        encoded.emplace_back(
            build_code(dict_index + kMixedCaseOffset, add_space),
            static_cast<std::uint32_t>(length + (add_space ? 1 : 0)));
      }
    }

    if (last_word) break;
    word_start = word_end + 1;
  }

  return encoded;
}

std::string decompress_mixed_case(Codeword const& bits) {
  const Parsed parsed = parse_groups(bits);
  auto const& groups = parsed.groups;

  std::string text;
  std::size_t next_separator = 0;
  std::size_t pos = 0;
  bool locked_lower = false;
  bool title_next = false;

  while (pos < groups.size()) {
    std::uint32_t continuation = 0;
    std::uint32_t count = 0;

    while (pos + count < groups.size() &&
           groups[pos + count] >= kTerminalValues) {
      if (count >= kMaxContinuationGroups) return {};
      continuation =
          continuation * kContinuationValues +
          (groups[pos + count] - kTerminalValues);
      if (continuation >= JSC_SIZE + kMixedCaseOffset) return {};
      ++count;
    }

    if (pos + count >= groups.size()) return {};

    const std::uint64_t index =
        static_cast<std::uint64_t>(continuation) * kTerminalValues +
        groups[pos + count] + group_base(count);
    if (index >= JSC_SIZE + kMixedCaseOffset) break;

    if (index == kTokLowerLock) {
      locked_lower = true;
      title_next = false;
    } else if (index == kTokUpperLock) {
      locked_lower = false;
      title_next = false;
    } else if (index == kTokTitleNext) {
      title_next = true;
    } else {
      std::string word(
          jsc_word(static_cast<std::uint32_t>(index - kMixedCaseOffset)));
      if (title_next) {
        bool capitalized = false;
        for (char& c : word) {
          if (is_alpha(c)) {
            if (!capitalized) {
              c = to_upper_ascii(c);
              capitalized = true;
            } else {
              c = to_lower_ascii(c);
            }
          }
        }
        title_next = false;
      } else if (locked_lower) {
        for (char& c : word) c = to_lower_ascii(c);
      }
      text.append(word);
    }

    if (next_separator < parsed.separators.size() &&
        parsed.separators[next_separator] == pos + count) {
      text.push_back(' ');
      ++next_separator;
    }

    pos += count + 1;
  }

  return text;
}

bool exists(std::string const& w, std::uint32_t* pIndex) {
  bool found = false;
  const std::uint32_t index = lookup(w, &found);
  if (pIndex) *pIndex = index;
  return found && jsc_word(index).size() == w.size();
}

// Rebuild the text -> on-air dictionary-index search table from the one
// immutable index -> text mapping. No second 262,144-element source table is
// needed, and the compressed codeword assignments remain identical.
namespace {
struct DictionaryIndex {
  std::vector<std::uint32_t> by_text;
  std::size_t max_length = 0;

  DictionaryIndex() {
    by_text.resize(JSC_SIZE);
    std::iota(by_text.begin(), by_text.end(), 0u);
    for (auto const index : by_text)
      max_length = std::max(max_length, jsc_word(index).size());
    std::sort(by_text.begin(), by_text.end(),
              [](std::uint32_t lhs, std::uint32_t rhs) {
      auto const a = jsc_word(lhs);
      auto const b = jsc_word(rhs);
      return a == b ? lhs < rhs : a < b;
    });
  }
};

DictionaryIndex const& dictionary_index() {
  static const DictionaryIndex index;
  return index;
}
}  // namespace

std::uint32_t lookup(const char* text, bool* ok) {
  if (ok) *ok = false;
  if (!text || !text[0]) return 0;
  auto const input = std::string_view(text);
  auto const& index = dictionary_index();
  for (std::size_t size = std::min(input.size(), index.max_length);
       size > 0; --size) {
    auto const wanted = input.substr(0, size);
    auto const it = std::lower_bound(
        index.by_text.begin(), index.by_text.end(), wanted,
        [](std::uint32_t candidate, std::string_view query) {
          return jsc_word(candidate) < query;
        });
    if (it == index.by_text.end()) continue;
    if (jsc_word(*it) == wanted) {
      if (ok) *ok = true;
      return *it;
    }
  }
  return 0;
}

std::uint32_t lookup(std::string const& w, bool* ok) {
  return lookup(w.c_str(), ok);
}

}  // namespace js8core::protocol::jsc
