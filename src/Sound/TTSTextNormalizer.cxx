// TTSTextNormalizer.cxx - rewrite text before it is passed to the speech engine
//
// SPDX-FileCopyrightText: 2026 James Turner
// SPDX-License-Identifier: GPL-2.0-or-later

#include "TTSTextNormalizer.hxx"

#include <cctype>

#include <simgear/debug/logstream.hxx>
#include <simgear/misc/sg_path.hxx>
#include <simgear/misc/strutils.hxx>
#include <simgear/props/props.hxx>
#include <simgear/props/props_io.hxx>
#include <simgear/structure/exception.hxx>

namespace {

// UTF-8 encoding of U+2019 RIGHT SINGLE QUOTATION MARK, which is commonly
// used in place of an ASCII apostrophe
const char RIGHT_QUOTE[] = "\xE2\x80\x99";

bool isTokenChar(unsigned char c)
{
    return std::isalnum(c) || c == '\'';
}

// replace typographic apostrophes with ASCII ones, so "Int’l" matches "int'l"
std::string normalizeApostrophes(const std::string& s)
{
    std::string result;
    result.reserve(s.size());
    for (size_t i = 0; i < s.size();) {
        if (s.compare(i, 3, RIGHT_QUOTE) == 0) {
            result += '\'';
            i += 3;
        } else {
            result += s[i++];
        }
    }
    return result;
}

} // namespace

bool TTSTextNormalizer::addSubstitution(const std::string& match,
                                        const std::string& replacement,
                                        bool caseSensitive)
{
    const std::string key = normalizeApostrophes(match);
    if (key.empty()) {
        SG_LOG(SG_SOUND, SG_WARN, "TTSTextNormalizer: ignoring empty match");
        return false;
    }

    for (unsigned char c : key) {
        if (!isTokenChar(c)) {
            SG_LOG(SG_SOUND, SG_WARN, "TTSTextNormalizer: match '" << match << "' must be a single word (letters, digits, apostrophes)");
            return false;
        }
    }

    if (caseSensitive) {
        _sensitive[key] = replacement;
    } else {
        _insensitive[simgear::strutils::lowercase(key)] = replacement;
    }
    return true;
}

size_t TTSTextNormalizer::loadFromFile(const SGPath& path)
{
    SGPropertyNode_ptr root(new SGPropertyNode);
    try {
        readProperties(path, root);
    } catch (const sg_exception& e) {
        SG_LOG(SG_SOUND, SG_WARN, "TTSTextNormalizer: unable to read " << path << ": " << e.getFormattedMessage());
        return 0;
    }

    size_t added = 0;
    for (const auto& sub : root->getChildren("sub")) {
        if (addSubstitution(sub->getStringValue("match"),
                            sub->getStringValue("replace"),
                            sub->getBoolValue("case-sensitive", false))) {
            ++added;
        }
    }
    return added;
}

std::string TTSTextNormalizer::apply(const std::string& text) const
{
    if (size() == 0) {
        return text;
    }

    std::string result;
    result.reserve(text.size() + 16);

    // note strutils::split_on_any_of is not a good fit here, we need to
    // preserve whitespace and punctuation correctly for the synthesizer.
    size_t i = 0;
    while (i < text.size()) {
        // a token is a run of token characters, where a typographic
        // apostrophe counts as one
        size_t end = i;
        std::string token;
        while (end < text.size()) {
            if (text.compare(end, 3, RIGHT_QUOTE) == 0) {
                token += '\'';
                end += 3;
            } else if (isTokenChar(static_cast<unsigned char>(text[end]))) {
                token += text[end++];
            } else {
                break;
            }
        }

        if (end == i) {
            // not a token character, copy through unchanged
            result += text[i++];
            continue;
        }

        auto it = _sensitive.find(token);
        if (it != _sensitive.end()) {
            result += it->second;
            i = end;
            continue;
        }

        it = _insensitive.find(simgear::strutils::lowercase(token));
        if (it != _insensitive.end()) {
            result += it->second;
        } else {
            result.append(text, i, end - i);
        }
        i = end;
    }

    return result;
}
