#include "command_args.h"

#include <cstring>

namespace core {

namespace {

bool isBlank(char c) { return c == ' ' || c == '\t'; }

}  // namespace

char* trim(char* s) {
    while (isBlank(*s)) ++s;
    char* end = s + strlen(s);
    while (end > s && isBlank(end[-1])) *--end = '\0';
    return s;
}

char* argsOf(char* cmd, const char* word) {
    const size_t n = strlen(word);
    if (strncmp(cmd, word, n) != 0 || (cmd[n] != '\0' && !isBlank(cmd[n]))) return nullptr;
    return trim(cmd + n);
}

}  // namespace core
