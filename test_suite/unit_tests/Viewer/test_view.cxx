// SPDX-FileCopyrightText: 2026 James Turner <james@flightgear.org>
// SPDX-License-Identifier: GPL-2.0-or-later

#include "config.h"

#include "test_view.hxx"

#include <cmath>
#include <memory>
#include <sstream>
#include <string>

#include "test_suite/FGTestApi/testGlobals.hxx"

#include <simgear/math/SGMisc.hxx>
#include <simgear/props/props.hxx>

#include <Main/fg_props.hxx>
#include <Main/globals.hxx>
#include <Viewer/view.hxx>

using flightgear::View;

namespace {

// signed difference a - b, in the range [-180, 180)
double signedDiff(double a, double b)
{
    return SGMiscd::normalizePeriodic(-180.0, 180.0, a - b);
}

std::unique_ptr<View> makeView(View::ViewType type)
{
    // View::createFromProperties expects <view><type/><name/><config/></view>
    auto viewNode = globals->get_props()->getNode("sim/view", 0, true);
    viewNode->setStringValue("name", "TestView");
    viewNode->setStringValue("type", type == View::FG_LOOKAT ? "lookat" : "lookfrom");
    viewNode->setBoolValue("internal", type == View::FG_LOOKFROM);

    // this is not quite correct (FG has LOOKFROM views which are not limited),
    // but we care about tesing the limited behaviour
    auto config = viewNode->getChild("config", 0, true);
    config->setBoolValue("limits/enabled", type == View::FG_LOOKFROM);
    return std::unique_ptr<View>(View::createFromProperties(config));
}

struct Trace {
    bool converged = false;
    bool monotonic = true; // never reversed direction on the way
    double travel = 0.0;   // total unwrapped angle swept, degrees
    double final = 0.0;
    int frames = 0;
};

// Run the heading interpolation until it settles at the goal (or we give up).
// 'start' is set raw, i.e. deliberately not normalised, as happens when the
// heading comes from view config or the property tree.
Trace interpolate(View* v, double start, double goal, double dt = 0.016, int maxFrames = 200)
{
    v->setHeadingOffset_deg(start);
    v->setGoalHeadingOffset_deg(goal);

    Trace t;
    double prev = v->getHeadingOffset_deg();
    double lastSign = 0.0;

    for (int i = 0; i < maxFrames; ++i) {
        v->update(dt);
        ++t.frames;

        const double now = v->getHeadingOffset_deg();
        const double step = signedDiff(now, prev);
        prev = now;

        t.travel += std::fabs(step);
        if (step != 0.0) {
            const double sign = std::copysign(1.0, step);
            if ((lastSign != 0.0) && (sign != lastSign)) {
                t.monotonic = false;
            }
            lastSign = sign;
        }

        if (std::fabs(signedDiff(now, goal)) < 1e-6) {
            t.converged = true;
            break;
        }
    }

    t.final = v->getHeadingOffset_deg();
    return t;
}

std::string describe(View::ViewType type, double start, double goal)
{
    std::ostringstream os;
    os << (type == View::FG_LOOKAT ? "lookat" : "lookfrom") << " " << start << " -> " << goal;
    return os.str();
}

} // namespace

void ViewTests::setUp()
{
    FGTestApi::setUp::initTestGlobals("View");
}

void ViewTests::tearDown()
{
    FGTestApi::tearDown::shutdownTestGlobals();
}

void ViewTests::testHeadingInterpolationTable()
{
    // direction: +1 = increasing heading (turning right), -1 = decreasing.
    // sweep: total angle expected to be swept, in degrees.
    struct Case {
        View::ViewType type;
        double start, goal;
        int direction;
        double sweep;
    };

    const auto LF = View::FG_LOOKFROM;
    const auto LA = View::FG_LOOKAT;

    const Case cases[] = {
        // trivial moves, identical for both types
        {LF, 0, 90, +1, 90},
        {LA, 0, 90, +1, 90},
        {LF, 0, 270, -1, 90},
        {LA, 0, 270, -1, 90},
        {LF, 30, 60, +1, 30},
        {LA, 60, 30, -1, 30},

        // across the 0/360 seam: both types go the short way, via zero
        {LF, 350, 10, +1, 20},
        {LA, 350, 10, +1, 20},
        {LF, 10, 350, -1, 20},
        {LA, 10, 350, -1, 20},

        // the cases from #3433 (225 and 135 degree numpad views). Look-at
        // views take the short way via the rear, look-from views never cross
        // 180, so sweep the long way via the front.
        {LA, 225, 135, -1, 90},
        {LF, 225, 135, +1, 270},
        {LA, 135, 225, +1, 90},
        {LF, 135, 225, -1, 270},
        {LF, 225, 315, +1, 90},
        {LF, 135, 45, -1, 90},

        // moving around the rear without crossing it is the same for both
        {LF, 100, 170, +1, 70},
        {LF, 260, 190, -1, 70},

        // heading not normalised on entry: -90 is 270, 450 is 90
        {LF, -90, 270, 0, 0},
        {LA, -90, 270, 0, 0},
        {LF, 450, 90, 0, 0},
        {LF, -90, 90, +1, 180},
        {LF, 450, 0, -1, 90},
        {LA, 450, 0, -1, 90},

        // already at the goal, or within the 1 degree snap distance
        {LF, 45, 45, 0, 0},
        {LA, 45, 45.5, 0, 0},
    };

    for (const auto& c : cases) {
        const auto label = describe(c.type, c.start, c.goal);
        auto v = makeView(c.type);
        const auto t = interpolate(v.get(), c.start, c.goal);

        CPPUNIT_ASSERT_MESSAGE(label + ": did not converge", t.converged);
        CPPUNIT_ASSERT_MESSAGE(label + ": reversed direction", t.monotonic);

        if (c.direction == 0) {
            CPPUNIT_ASSERT_MESSAGE(label + ": moved but should be at goal already",
                                   t.travel < 1.5);
        } else {
            // a snap at the end can add up to 1 degree, plus step granularity
            CPPUNIT_ASSERT_DOUBLES_EQUAL_MESSAGE(label + ": swept wrong angle",
                                                 c.sweep, t.travel, 1.5);

            // the direction of the (unwrapped) travel: first non-trivial step.
            // Re-run one step from start and check the sign.
            v->setHeadingOffset_deg(c.start);
            v->setGoalHeadingOffset_deg(c.goal);
            const double before = v->getHeadingOffset_deg();
            v->update(0.016);
            const double step = signedDiff(v->getHeadingOffset_deg(), before);
            CPPUNIT_ASSERT_MESSAGE(label + ": wrong direction",
                                   (step > 0.0) == (c.direction > 0));
        }
    }
}

void ViewTests::testHeadingInterpolationLargeTimestep()
{
    // a long frame (hitch, or paused-then-resumed) must still land exactly on
    // the goal, and not overshoot or oscillate. Only the end state is checked
    // since the intermediate steps are too coarse to unwrap.
    for (auto type : {View::FG_LOOKFROM, View::FG_LOOKAT}) {
        auto v = makeView(type);
        for (double dt : {0.1, 0.5, 1.0, 5.0}) {
            for (double start : {0.0, 90.0, 225.0, 359.0}) {
                for (double goal : {0.0, 135.0, 225.0, 359.0}) {
                    const auto label = describe(type, start, goal) + " dt=" + std::to_string(dt);
                    const auto t = interpolate(v.get(), start, goal, dt, 10);
                    CPPUNIT_ASSERT_MESSAGE(label + ": did not converge", t.converged);
                }
            }
        }
    }

    // zero length frame: nothing should move
    auto v = makeView(View::FG_LOOKFROM);
    v->setHeadingOffset_deg(10.0);
    v->setGoalHeadingOffset_deg(200.0);
    v->update(0.0);
    CPPUNIT_ASSERT_DOUBLES_EQUAL(10.0, v->getHeadingOffset_deg(), 1e-9);
}

void ViewTests::testHeadingInterpolationSweep()
{
    // every start/goal pair on a grid, including the 0/360 and 180 seams
    const double step = 7.5;

    for (auto type : {View::FG_LOOKFROM, View::FG_LOOKAT}) {
        auto v = makeView(type);

        for (double start = 0.0; start < 360.0; start += step) {
            for (double goal = 0.0; goal < 360.0; goal += step) {
                const auto label = describe(type, start, goal);
                const auto t = interpolate(v.get(), start, goal);

                CPPUNIT_ASSERT_MESSAGE(label + ": did not converge", t.converged);
                CPPUNIT_ASSERT_MESSAGE(label + ": reversed direction", t.monotonic);
                CPPUNIT_ASSERT_DOUBLES_EQUAL_MESSAGE(label + ": missed goal", 0.0,
                                                     signedDiff(t.final, goal), 1e-6);

                if (type == View::FG_LOOKAT) {
                    // always the shortest way round
                    const double shortest = std::fabs(signedDiff(goal, start));
                    CPPUNIT_ASSERT_MESSAGE(label + ": took the long way", t.travel <= shortest + 1.5);
                } else {
                    // never crosses +/-180: the swept angle is the plain
                    // difference between the signed headings
                    const double expected = std::fabs(signedDiff(goal, 0.0) - signedDiff(start, 0.0));
                    CPPUNIT_ASSERT_DOUBLES_EQUAL_MESSAGE(label + ": crossed the rear", expected,
                                                         t.travel, 1.5);
                }
            }
        }
    }
}
