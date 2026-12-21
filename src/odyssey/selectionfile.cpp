#include <algorithm>
#include <cctype>
#include <limits>

#include "selectionfile.hpp"

namespace odyssey::selectionfile {
namespace {

/** the name as it is written to the file: one line */
std::string oneLine(std::string text) {
    std::replace_if(text.begin(), text.end(), [](char c) { return c == '\r' || c == '\n'; }, ' ');
    return text;
}

/** a whole line of decimal digits (spaces around it allowed) */
std::optional<std::size_t> parseIndex(const std::string& text) {
    std::size_t begin = 0;
    std::size_t end = text.size();
    while (begin < end && std::isspace(static_cast<unsigned char>(text[begin]))) begin++;
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) end--;
    if (begin == end) return std::nullopt;
    std::size_t value = 0;
    for (std::size_t i = begin; i < end; i++) {
        if (text[i] < '0' || text[i] > '9') return std::nullopt;
        const std::size_t digit = static_cast<std::size_t>(text[i] - '0');
        if (value > (std::numeric_limits<std::size_t>::max() - digit) / 10) return std::nullopt;
        value = value * 10 + digit;
    }
    return value;
}

} // namespace

std::string format(const std::string& name, std::size_t index) {
    return oneLine(name) + "\n" + std::to_string(index) + "\n";
}

std::optional<std::size_t> resolve(const std::string& contents, const std::vector<std::string>& names) {
    const std::size_t firstBreak = contents.find('\n');
    std::string name = contents.substr(0, firstBreak);
    if (!name.empty() && name.back() == '\r') name.pop_back();
    std::optional<std::size_t> index;
    if (firstBreak != std::string::npos) {
        const std::size_t secondBreak = contents.find('\n', firstBreak + 1);
        index = parseIndex(contents.substr(firstBreak + 1, secondBreak == std::string::npos
                                                               ? std::string::npos
                                                               : secondBreak - firstBreak - 1));
    }
    // an empty name is a real name only when an index line follows: an empty
    // file, or a lone line break, is not a saved selection
    if (name.empty() && !index) return std::nullopt;

    if (index && *index < names.size() && oneLine(names[*index]) == name) return index;
    for (std::size_t i = 0; i < names.size(); i++)
        if (oneLine(names[i]) == name) return i;
    return std::nullopt;
}

} // namespace odyssey::selectionfile
