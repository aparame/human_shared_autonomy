#include "sac/term_ui.hpp"

#include <unistd.h>

#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>

namespace sac::ui {

bool colorEnabled() {
    static const bool on = [] {
        if (std::getenv("NO_COLOR") != nullptr) return false;
        const char* term = std::getenv("TERM");
        if (term == nullptr || std::strcmp(term, "dumb") == 0) return false;
        return isatty(STDOUT_FILENO) == 1;
    }();
    return on;
}

namespace {
std::string wrap(const char* code, const std::string& s) {
    return colorEnabled() ? std::string("\x1b[") + code + "m" + s + "\x1b[0m" : s;
}
}  // namespace

std::string bold(const std::string& s) { return wrap("1", s); }
std::string dim(const std::string& s) { return wrap("2", s); }
std::string cyan(const std::string& s) { return wrap("36", s); }
std::string green(const std::string& s) { return wrap("32", s); }
std::string yellow(const std::string& s) { return wrap("33", s); }
std::string red(const std::string& s) { return wrap("31", s); }
std::string inverse(const std::string& s) { return wrap("7", s); }

void stepBanner(int step, int total, const std::string& title) {
    std::ostringstream head;
    head << "STEP " << step << " of " << total << "  ·  " << title << " ";
    std::string rule;
    for (std::size_t i = head.str().size(); i < 66; ++i) rule += "─";
    std::cout << "\n" << cyan("── ") << bold(cyan(head.str())) << cyan(rule) << "\n";
}

void para(const std::string& text) {
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) std::cout << "   " << line << '\n';
}

void ok(const std::string& text) { std::cout << "   " << green("✓ " + text) << '\n'; }
void warn(const std::string& text) { std::cout << "   " << yellow("! " + text) << '\n'; }
void error(const std::string& text) { std::cout << "   " << red("✗ " + text) << '\n'; }

}  // namespace sac::ui
