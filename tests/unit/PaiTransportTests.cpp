#include "PaiStdioLineReader.h"
#include "TestFramework.h"

#include <sstream>
#include <string>

TEST_CASE("PAI bounded line reader accepts exact limit") {
    std::istringstream input("abc\n");
    std::string line;
    CHECK(Pai::Transport::ReadBoundedLine(input, line, 3) == Pai::Transport::LineReadStatus::Line);
    CHECK(line == "abc");
}

TEST_CASE("PAI bounded line reader rejects over-limit input") {
    std::istringstream input("abcd\n");
    std::string line;
    CHECK(Pai::Transport::ReadBoundedLine(input, line, 3) == Pai::Transport::LineReadStatus::TooLarge);
    CHECK(line.empty());
}

TEST_CASE("PAI bounded line reader drains oversized line and preserves next request") {
    std::istringstream input("this line is far too long\nOK\n");
    std::string line;
    CHECK(Pai::Transport::ReadBoundedLine(input, line, 3) == Pai::Transport::LineReadStatus::TooLarge);
    CHECK(line.empty());
    CHECK(Pai::Transport::ReadBoundedLine(input, line, 3) == Pai::Transport::LineReadStatus::Line);
    CHECK(line == "OK");
}

TEST_CASE("PAI bounded line reader rejects oversized unterminated EOF line") {
    std::istringstream input("abcd");
    std::string line;
    CHECK(Pai::Transport::ReadBoundedLine(input, line, 3) == Pai::Transport::LineReadStatus::TooLarge);
    CHECK(line.empty());
}

TEST_CASE("PAI bounded line reader accepts exact limit at EOF") {
    std::istringstream input("abc");
    std::string line;
    CHECK(Pai::Transport::ReadBoundedLine(input, line, 3) == Pai::Transport::LineReadStatus::Line);
    CHECK(line == "abc");
}
