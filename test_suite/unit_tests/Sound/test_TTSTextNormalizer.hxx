// SPDX-FileCopyrightText: (C) 2026 James Turner
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <cppunit/TestFixture.h>
#include <cppunit/extensions/HelperMacros.h>

class TTSTextNormalizerTests : public CppUnit::TestFixture
{
    CPPUNIT_TEST_SUITE(TTSTextNormalizerTests);
    CPPUNIT_TEST(testBasicReplacement);
    CPPUNIT_TEST(testWholeTokenOnly);
    CPPUNIT_TEST(testApostrophes);
    CPPUNIT_TEST(testCaseSensitivity);
    CPPUNIT_TEST(testInvalidMatch);
    CPPUNIT_TEST(testLoadDefaultFile);
    CPPUNIT_TEST_SUITE_END();

public:
    void setUp() {}
    void tearDown() {}

    void testBasicReplacement();
    void testWholeTokenOnly();
    void testApostrophes();
    void testCaseSensitivity();
    void testInvalidMatch();
    void testLoadDefaultFile();
};
