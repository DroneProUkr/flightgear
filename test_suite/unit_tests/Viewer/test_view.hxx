// SPDX-FileCopyrightText: 2026 James Turner <james@flightgear.org>
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <cppunit/TestFixture.h>
#include <cppunit/extensions/HelperMacros.h>

class ViewTests : public CppUnit::TestFixture
{
    CPPUNIT_TEST_SUITE(ViewTests);
    CPPUNIT_TEST(testHeadingInterpolationTable);
    CPPUNIT_TEST(testHeadingInterpolationLargeTimestep);
    CPPUNIT_TEST(testHeadingInterpolationSweep);
    CPPUNIT_TEST_SUITE_END();

public:
    void setUp();
    void tearDown();

    void testHeadingInterpolationTable();
    void testHeadingInterpolationLargeTimestep();
    void testHeadingInterpolationSweep();
};
