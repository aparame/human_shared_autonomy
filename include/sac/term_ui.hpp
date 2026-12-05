#pragma once
// Small helpers for readable terminal output: colour (auto-off when stdout is
// not a terminal, TERM=dumb or NO_COLOR is set), step banners, and
// consistently marked info / success / warning / error lines.

#include <string>

namespace sac::ui {

bool colorEnabled();

// Wrap text in an ANSI style if colour is on.
std::string bold(const std::string& s);
std::string dim(const std::string& s);
std::string cyan(const std::string& s);
std::string green(const std::string& s);
std::string yellow(const std::string& s);
std::string red(const std::string& s);
std::string inverse(const std::string& s);

// ── STEP 2 of 4 · Table surface ─────────────────
void stepBanner(int step, int total, const std::string& title);
// Indented explanatory text; each '\n' starts a new indented line.
void para(const std::string& text);
void ok(const std::string& text);     //   ✓ text   (green)
void warn(const std::string& text);   //   ! text   (yellow)
void error(const std::string& text);  //   ✗ text   (red)

}  // namespace sac::ui
