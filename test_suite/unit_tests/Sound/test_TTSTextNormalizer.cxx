// SPDX-FileCopyrightText: (C) 2026 James Turner
// SPDX-License-Identifier: GPL-2.0-or-later

#include "test_TTSTextNormalizer.hxx"

#include <Sound/TTSTextNormalizer.hxx>

#include <simgear/misc/sg_path.hxx>

#include <Main/globals.hxx>

#include "test_suite/FGTestApi/testGlobals.hxx"

void TTSTextNormalizerTests::testBasicReplacement()
{
    TTSTextNormalizer n;
    CPPUNIT_ASSERT(n.addSubstitution("intl", "international"));

    CPPUNIT_ASSERT_EQUAL(std::string("Boston international, cleared to land"),
                         n.apply("Boston Intl, cleared to land"));
    CPPUNIT_ASSERT_EQUAL(std::string("Boston international."),
                         n.apply("Boston Intl."));
    CPPUNIT_ASSERT_EQUAL(std::string("nothing to change"),
                         n.apply("nothing to change"));
    CPPUNIT_ASSERT_EQUAL(std::string(), n.apply(std::string()));
}

void TTSTextNormalizerTests::testWholeTokenOnly()
{
    TTSTextNormalizer n;
    n.addSubstitution("intl", "international");

    CPPUNIT_ASSERT_EQUAL(std::string("intlx xintl intl2"),
                         n.apply("intlx xintl intl2"));
}

void TTSTextNormalizerTests::testApostrophes()
{
    TTSTextNormalizer n;
    n.addSubstitution("int'l", "international");

    CPPUNIT_ASSERT_EQUAL(std::string("Denver international"), n.apply("Denver Int'l"));
    // typographic apostrophe in the text
    CPPUNIT_ASSERT_EQUAL(std::string("Denver international"),
                         n.apply("Denver Int\xE2\x80\x99l"));

    // typographic apostrophe in the pattern
    TTSTextNormalizer n2;
    n2.addSubstitution("int\xE2\x80\x99l", "international");
    CPPUNIT_ASSERT_EQUAL(std::string("Denver international"), n2.apply("Denver int'l"));
}

void TTSTextNormalizerTests::testCaseSensitivity()
{
    TTSTextNormalizer n;
    n.addSubstitution("St", "Saint", true);

    CPPUNIT_ASSERT_EQUAL(std::string("Saint Louis"), n.apply("St Louis"));
    CPPUNIT_ASSERT_EQUAL(std::string("st Louis"), n.apply("st Louis"));
}

void TTSTextNormalizerTests::testInvalidMatch()
{
    TTSTextNormalizer n;
    CPPUNIT_ASSERT(!n.addSubstitution("", "x"));
    CPPUNIT_ASSERT(!n.addSubstitution("two words", "x"));
    CPPUNIT_ASSERT(!n.addSubstitution("a.b", "x"));
    CPPUNIT_ASSERT_EQUAL(size_t(0), n.size());
}

void TTSTextNormalizerTests::testLoadDefaultFile()
{
    FGTestApi::setUp::initTestGlobals("TTSTextNormalizer");

    TTSTextNormalizer n;
    const SGPath file = globals->get_fg_root() / "ATC" / "tts-substitutions.xml";
    CPPUNIT_ASSERT(n.loadFromFile(file) >= 2);

    CPPUNIT_ASSERT_EQUAL(std::string("Logan international"), n.apply("Logan Intl"));
    CPPUNIT_ASSERT_EQUAL(std::string("Logan international"), n.apply("Logan Int'l"));

    // missing file adds nothing
    TTSTextNormalizer empty;
    CPPUNIT_ASSERT_EQUAL(size_t(0), empty.loadFromFile(SGPath("/nonexistent/tts.xml")));

    FGTestApi::tearDown::shutdownTestGlobals();
}
