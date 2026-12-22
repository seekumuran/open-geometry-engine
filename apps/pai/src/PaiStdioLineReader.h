#pragma once

#include <istream>
#include <string>

namespace Pai::Transport {

// Reads one newline-delimited request while retaining at most maxBytes.
// Oversized lines are drained to the next newline, preserving framing.
enum class LineReadStatus { Line, TooLarge, End, Error };

inline LineReadStatus ReadBoundedLine(std::istream& input, std::string& line, std::size_t maxBytes) {
    line.clear();
    bool tooLarge = false;
    for (;;) {
        const auto ch = input.get();
        if (ch == std::char_traits<char>::eof()) {
            if (input.bad()) return LineReadStatus::Error;
            if (line.empty() && !tooLarge) return LineReadStatus::End;
            return tooLarge ? LineReadStatus::TooLarge : LineReadStatus::Line;
        }
        if (ch == '\n') return tooLarge ? LineReadStatus::TooLarge : LineReadStatus::Line;
        if (!tooLarge) {
            if (line.size() == maxBytes) {
                tooLarge = true;
                line.clear();
            } else {
                line.push_back(static_cast<char>(ch));
            }
        }
    }
}

} // namespace Pai::Transport
