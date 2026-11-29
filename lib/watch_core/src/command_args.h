// Splitting console commands into words, in place. Blanks are spaces and tabs.
#pragma once

namespace core {

// Strips leading and trailing blanks; returns the start of what remains.
char* trim(char* s);

// The trimmed arguments when `cmd` is `word` alone or followed by a blank,
// else nullptr ("otapass" is not "ota").
char* argsOf(char* cmd, const char* word);

}  // namespace core
