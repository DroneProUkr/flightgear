// TTSTextNormalizer.hxx - rewrite text before it is passed to the speech engine
//
// SPDX-FileCopyrightText: 2026 James Turner
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <string>
#include <unordered_map>

class SGPath;

/**
 * Replaces abbreviations and other words that the speech synthesizer
 * pronounces poorly (e.g. "Intl" in airport names) with text it can
 * speak. Only the text sent to the synthesizer is changed; the text
 * displayed on screen is not affected.
 *
 * Matching is by whole token: a token is a run of letters, digits and
 * apostrophes, so "Int'l" is one token and "Intl." is the token "Intl"
 * followed by a full stop. Patterns are therefore single tokens;
 * multi-word patterns are not supported. Matching is case-insensitive
 * unless an entry says otherwise.
 *
 * Instances are not modified once loaded, so apply() may be called from
 * a worker thread as long as loading has finished first.
 */
class TTSTextNormalizer
{
public:
    /**
     * Add a substitution. Returns false (and logs) if \p match is empty
     * or is not a single token.
     */
    bool addSubstitution(const std::string& match,
                         const std::string& replacement,
                         bool caseSensitive = false);

    /**
     * Load substitutions from a property-list XML file containing
     * repeated <sub> elements, each with <match> and <replace> children
     * and an optional <case-sensitive> bool. Returns the number of
     * substitutions added; a missing or unreadable file adds none.
     */
    size_t loadFromFile(const SGPath& path);

    /// Return \p text with all known tokens replaced.
    std::string apply(const std::string& text) const;

    size_t size() const { return _insensitive.size() + _sensitive.size(); }

private:
    // keyed by the lower-cased match (insensitive) or the exact match (sensitive)
    std::unordered_map<std::string, std::string> _insensitive;
    std::unordered_map<std::string, std::string> _sensitive;
};
