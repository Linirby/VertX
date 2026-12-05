#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "lili2d/geometry.hpp"
#include "lili2d/render/common/camera.hpp"

using namespace lili;
using Catch::Matchers::WithinAbs;

TEST_CASE("Vec2 Basic Operations", "[geometry][vec2]")
{
    SECTION("Constructors and Default Values")
    {
        Vec2 v0;
        CHECK(v0.x == 0.0f);
        CHECK(v0.y == 0.0f);

        Vec2 v1(3.0f, 4.0f);
        CHECK(v1.x == 3.0f);
        CHECK(v1.y == 4.0f);
    }

    SECTION("Negation and Arithmetic Operators")
    {
        Vec2 a(2.0f, -3.0f);
        Vec2 neg = -a;
        CHECK(neg.x == -2.0f);
        CHECK(neg.y == 3.0f);

        Vec2 b(1.0f, 5.0f);
        Vec2 sum = a + b;
        CHECK(sum.x == 3.0f);
        CHECK(sum.y == 2.0f);

        Vec2 diff = a - b;
        CHECK(diff.x == 1.0f);
        CHECK(diff.y == -8.0f);

        Vec2 scaled = a * 2.0f;
        CHECK(scaled.x == 4.0f);
        CHECK(scaled.y == -6.0f);
    }

    SECTION("Compound Assignment Operators")
    {
        Vec2 v(1.0f, 2.0f);
        v += Vec2(3.0f, 4.0f);
        CHECK(v == Vec2(4.0f, 6.0f));

        v -= Vec2(1.0f, 2.0f);
        CHECK(v == Vec2(3.0f, 4.0f));

        v *= 2.0f;
        CHECK(v == Vec2(6.0f, 8.0f));
    }

    SECTION("Dot and Cross Product")
    {
        Vec2 a(1.0f, 2.0f);
        Vec2 b(3.0f, 4.0f);
        CHECK(a.dot(b) == 11.0f);
        CHECK(a.cross(b) == -2.0f);
    }

    SECTION("Length and Normalization")
    {
        Vec2 v(3.0f, 4.0f);
        CHECK_THAT(v.length(), WithinAbs(5.0f, 0.0001f));

        Vec2 norm = v.normalized();
        CHECK_THAT(norm.x, WithinAbs(0.6f, 0.0001f));
        CHECK_THAT(norm.y, WithinAbs(0.8f, 0.0001f));
        CHECK_THAT(norm.length(), WithinAbs(1.0f, 0.0001f));
    }

    SECTION("Lerp")
    {
        Vec2 a(0.0f, 0.0f);
        Vec2 b(10.0f, 20.0f);
        Vec2 mid = a.lerp(b, 0.5f);
        CHECK(mid.x == 5.0f);
        CHECK(mid.y == 10.0f);
    }
}

TEST_CASE("Vec3 Basic Operations", "[geometry][vec3]")
{
    Vec3 a(1.0f, 2.0f, 3.0f);
    Vec3 b(4.0f, 5.0f, 6.0f);

    SECTION("Arithmetic")
    {
        Vec3 sum = a + b;
        CHECK(sum.x == 5.0f);
        CHECK(sum.y == 7.0f);
        CHECK(sum.z == 9.0f);

        Vec3 diff = b - a;
        CHECK(diff.x == 3.0f);
        CHECK(diff.y == 3.0f);
        CHECK(diff.z == 3.0f);

        Vec3 scaled = a * 2.0f;
        CHECK(scaled.x == 2.0f);
        CHECK(scaled.y == 4.0f);
        CHECK(scaled.z == 6.0f);
    }

    SECTION("Dot Product and Cross Product")
    {
        CHECK(a.dot(b) == 32.0f);

        Vec3 x(1.0f, 0.0f, 0.0f);
        Vec3 y(0.0f, 1.0f, 0.0f);
        Vec3 z = x.cross(y);
        CHECK(z.x == 0.0f);
        CHECK(z.y == 0.0f);
        CHECK(z.z == 1.0f);
    }
}

TEST_CASE("Vec4 Basic Operations", "[geometry][vec4]")
{
    Vec4 a(1.0f, 2.0f, 3.0f, 4.0f);
    Vec4 b(5.0f, 6.0f, 7.0f, 8.0f);

    Vec4 sum = a + b;
    CHECK(sum.x == 6.0f);
    CHECK(sum.y == 8.0f);
    CHECK(sum.z == 10.0f);
    CHECK(sum.w == 12.0f);
}

TEST_CASE("Mat3 Transformations", "[geometry][mat3]")
{
    SECTION("Identity Matrix")
    {
        Mat3 id = Mat3::identity();
        Vec2 p(5.0f, 10.0f);
        Vec2 tp = id.transformPoint(p);
        CHECK(tp.x == 5.0f);
        CHECK(tp.y == 10.0f);
        CHECK(id.determinant() == 1.0f);
    }

    SECTION("Translation")
    {
        Mat3 t = Mat3::translate(Vec2(10.0f, -5.0f));
        Vec2 p(3.0f, 4.0f);
        Vec2 tp = t.transformPoint(p);
        CHECK(tp.x == 13.0f);
        CHECK(tp.y == -1.0f);

        Vec2 v(3.0f, 4.0f);
        Vec2 tv = t.transformVector(v);
        CHECK(tv.x == 3.0f);
        CHECK(tv.y == 4.0f);
    }

    SECTION("Scale")
    {
        Mat3 s = Mat3::scale(Vec2(2.0f, 3.0f));
        Vec2 p(4.0f, 5.0f);
        Vec2 tp = s.transformPoint(p);
        CHECK(tp.x == 8.0f);
        CHECK(tp.y == 15.0f);
    }

    SECTION("Rotation")
    {
        float rad = static_cast<float>(M_PI) / 2.0f; // 90 degrees
        Mat3 r = Mat3::rotation(rad);
        Vec2 p(1.0f, 0.0f);
        Vec2 tp = r.transformPoint(p);
        CHECK_THAT(tp.x, WithinAbs(0.0f, 0.0001f));
        CHECK_THAT(tp.y, WithinAbs(1.0f, 0.0001f));
    }

    SECTION("Matrix Inversion")
    {
        Mat3 t = Mat3::translate(Vec2(10.0f, 20.0f));
        Mat3 inv = t.inverse();
        Mat3 result = t * inv;
        Vec2 p(7.0f, 9.0f);
        Vec2 tp = result.transformPoint(p);
        CHECK_THAT(tp.x, WithinAbs(7.0f, 0.0001f));
        CHECK_THAT(tp.y, WithinAbs(9.0f, 0.0001f));
    }

    SECTION("Orthographic Projection")
    {
        Mat3 ortho = Mat3::orthographic(0.0f, 800.0f, 0.0f, 600.0f);
        Vec2 tl = ortho.transformPoint(Vec2(0.0f, 0.0f));
        CHECK_THAT(tl.x, WithinAbs(-1.0f, 0.0001f));
        CHECK_THAT(tl.y, WithinAbs(1.0f, 0.0001f));

        Vec2 br = ortho.transformPoint(Vec2(800.0f, 600.0f));
        CHECK_THAT(br.x, WithinAbs(1.0f, 0.0001f));
        CHECK_THAT(br.y, WithinAbs(-1.0f, 0.0001f));

        Vec2 center = ortho.transformPoint(Vec2(400.0f, 300.0f));
        CHECK_THAT(center.x, WithinAbs(0.0f, 0.0001f));
        CHECK_THAT(center.y, WithinAbs(0.0f, 0.0001f));
    }

    SECTION("Camera View and Projection")
    {
        Camera cam;
        cam.setPosition(Vec2(100.0f, 200.0f));
        Mat3 proj = cam.getProjection(800.0f, 600.0f);
        Vec2 tl = proj.transformPoint(Vec2(0.0f, 0.0f));
        CHECK_THAT(tl.x, WithinAbs(-1.0f, 0.0001f));
        CHECK_THAT(tl.y, WithinAbs(1.0f, 0.0001f));

        Mat3 view = cam.getViewMatrix(800.0f, 600.0f);
        Vec2 cam_center = view.transformPoint(Vec2(100.0f, 200.0f));
        CHECK_THAT(cam_center.x, WithinAbs(400.0f, 0.0001f));
        CHECK_THAT(cam_center.y, WithinAbs(300.0f, 0.0001f));

        Vec2 ndc_center = (proj * view).transformPoint(Vec2(100.0f, 200.0f));
        CHECK_THAT(ndc_center.x, WithinAbs(0.0f, 0.0001f));
        CHECK_THAT(ndc_center.y, WithinAbs(0.0f, 0.0001f));

        // In 2D, y increases downwards. Point below camera (y = 250) should map
        // below center (NDC y < 0)
        Vec2 below = (proj * view).transformPoint(Vec2(100.0f, 250.0f));
        CHECK_THAT(below.x, WithinAbs(0.0f, 0.0001f));
        CHECK(below.y < 0.0f);
    }
}

TEST_CASE("Math Utils", "[geometry][utils]")
{
    CHECK_THAT(degToRad(180.0f), WithinAbs(static_cast<float>(M_PI), 0.0001f));
    CHECK_THAT(radToDeg(static_cast<float>(M_PI)), WithinAbs(180.0f, 0.0001f));
}

TEST_CASE(
    "Geometry Type Traits and Compile-Time Constants",
    "[geometry][traits]"
)
{
    // Verify sizeof <= 16 bytes for pass-by-value guarantees
    static_assert(sizeof(Vec2) == 8);
    static_assert(sizeof(Point2) == 8);
    static_assert(sizeof(Vec3) == 12);
    static_assert(sizeof(Point3) == 12);
    static_assert(sizeof(Vec4) == 16);
    static_assert(sizeof(CircleShape) == 12);
    static_assert(sizeof(RectShape) == 16);
    static_assert(sizeof(LineShape) == 16);

    // Verify trivial / nothrow move constructors
    static_assert(std::is_nothrow_move_constructible_v<Vec2>);
    static_assert(std::is_nothrow_move_constructible_v<Vec3>);
    static_assert(std::is_nothrow_move_constructible_v<Vec4>);
    static_assert(std::is_nothrow_move_constructible_v<Point2>);
    static_assert(std::is_nothrow_move_constructible_v<Point3>);
    static_assert(std::is_nothrow_move_constructible_v<Mat3>);
    static_assert(std::is_nothrow_move_constructible_v<Mat4>);

    // Verify constexpr operations
    constexpr Vec2 cv(3.0f, 4.0f);
    constexpr Vec2 cv2 = cv + Vec2(1.0f, 2.0f);
    static_assert(cv2.x == 4.0f && cv2.y == 6.0f);

    constexpr float dot_val = cv.dot(cv2);
    static_assert(dot_val == 36.0f);

    constexpr RectShape rect_a{ Vec2(10.0f, 20.0f), Vec2(40.0f, 60.0f) };
    static_assert(rect_a.min.x == 10.0f && rect_a.min.y == 20.0f);
    static_assert(rect_a.max.x == 40.0f && rect_a.max.y == 60.0f);

    CHECK(contains(rect_a, Vec2(15.0f, 25.0f)));
    CHECK_FALSE(contains(rect_a, Vec2(5.0f, 25.0f)));

    RectShape rect_b = getRectShape(Vec2(10.0f, 20.0f), Vec2(30.0f, 40.0f));
    CHECK(rect_b.min == Vec2(10.0f, 20.0f));
    CHECK(rect_b.max == Vec2(40.0f, 60.0f));
}

TEST_CASE("RectShape Queries and Factories", "[geometry][rect]")
{
    RectShape box1 = getRectShape(Vec2(0.0f, 0.0f), Vec2(10.0f, 10.0f));
    RectShape box2 = getRectShape(Vec2(5.0f, 5.0f), Vec2(10.0f, 10.0f));
    RectShape box3 = getRectShape(Vec2(20.0f, 20.0f), Vec2(10.0f, 10.0f));
    RectShape inner = getRectShape(Vec2(2.0f, 2.0f), Vec2(4.0f, 4.0f));

    SECTION("Factories")
    {
        CHECK(box1.min == Vec2(0.0f, 0.0f));
        CHECK(box1.max == Vec2(10.0f, 10.0f));

        CircleShape circle{ Vec2(5.0f, 5.0f), 3.0f };
        RectShape from_circle = getRectShape(circle);
        CHECK(from_circle.min == Vec2(2.0f, 2.0f));
        CHECK(from_circle.max == Vec2(8.0f, 8.0f));

        LineShape line{ Vec2(8.0f, 2.0f), Vec2(2.0f, 6.0f) };
        RectShape from_line = getRectShape(line);
        CHECK(from_line.min == Vec2(2.0f, 2.0f));
        CHECK(from_line.max == Vec2(8.0f, 6.0f));
    }

    SECTION("Rect vs Rect Intersect, Overlaps, and Contains")
    {
        RectShape touching_edge =
            getRectShape(Vec2(10.0f, 0.0f), Vec2(10.0f, 10.0f));
        RectShape touching_corner =
            getRectShape(Vec2(10.0f, 10.0f), Vec2(10.0f, 10.0f));

        CHECK(intersect(box1, box2));
        CHECK(intersect(box2, box1));
        CHECK_FALSE(intersect(box1, box3));
        CHECK_FALSE(intersect(box3, box1));

        CHECK(overlaps(box1, box2));
        CHECK(overlaps(box2, box1));
        CHECK_FALSE(overlaps(box1, box3));

        CHECK(intersect(box1, touching_edge));
        CHECK_FALSE(overlaps(box1, touching_edge));

        CHECK(intersect(box1, touching_corner));
        CHECK_FALSE(overlaps(box1, touching_corner));

        CHECK(contains(box1, inner));
        CHECK_FALSE(contains(inner, box1));
        CHECK_FALSE(contains(box1, box2));
    }

    SECTION("Rect vs Circle Intersect, Overlaps, and Contains")
    {
        CircleShape inside{ Vec2(5.0f, 5.0f), 2.0f };
        CircleShape overlapping{ Vec2(12.0f, 5.0f), 3.0f };
        CircleShape tangent{ Vec2(13.0f, 5.0f), 3.0f };
        CircleShape far_away{ Vec2(20.0f, 20.0f), 2.0f };

        CHECK(intersect(box1, inside));
        CHECK(overlaps(box1, inside));
        CHECK(contains(box1, inside));

        CHECK(intersect(box1, overlapping));
        CHECK(overlaps(box1, overlapping));
        CHECK_FALSE(contains(box1, overlapping));

        CHECK(intersect(box1, tangent));
        CHECK_FALSE(overlaps(box1, tangent));
        CHECK_FALSE(contains(box1, tangent));

        CHECK_FALSE(intersect(box1, far_away));
        CHECK_FALSE(overlaps(box1, far_away));
        CHECK_FALSE(contains(box1, far_away));
    }

    SECTION("Rect vs Line Intersect, Overlaps, and Contains")
    {
        LineShape line_thru{ Vec2(-5.0f, 5.0f), Vec2(15.0f, 5.0f) };
        LineShape line_inside{ Vec2(2.0f, 2.0f), Vec2(8.0f, 8.0f) };
        LineShape line_touching{ Vec2(10.0f, -5.0f), Vec2(10.0f, 15.0f) };
        LineShape line_corner{ Vec2(10.0f, 10.0f), Vec2(15.0f, 15.0f) };
        LineShape line_miss{ Vec2(12.0f, 0.0f), Vec2(12.0f, 10.0f) };
        LineShape point_touching{ Vec2(10.0f, 5.0f), Vec2(10.0f, 5.0f) };
        LineShape point_inside{ Vec2(5.0f, 5.0f), Vec2(5.0f, 5.0f) };

        CHECK(intersect(box1, line_thru));
        CHECK(overlaps(box1, line_thru));
        CHECK_FALSE(contains(box1, line_thru));

        CHECK(intersect(box1, line_inside));
        CHECK(overlaps(box1, line_inside));
        CHECK(contains(box1, line_inside));

        CHECK(intersect(box1, line_touching));
        CHECK_FALSE(overlaps(box1, line_touching));
        CHECK_FALSE(contains(box1, line_touching));

        CHECK(intersect(box1, line_corner));
        CHECK_FALSE(overlaps(box1, line_corner));

        CHECK_FALSE(intersect(box1, line_miss));
        CHECK_FALSE(overlaps(box1, line_miss));

        CHECK(intersect(box1, point_touching));
        CHECK_FALSE(overlaps(box1, point_touching));
        CHECK(contains(box1, point_touching));

        CHECK(intersect(box1, point_inside));
        CHECK(overlaps(box1, point_inside));
        CHECK(contains(box1, point_inside));
    }

    SECTION("Rect vs Point Containment, Intersect, and Overlaps")
    {
        CHECK(contains(box1, Vec2(5.0f, 5.0f)));
        CHECK(intersect(box1, Vec2(5.0f, 5.0f)));
        CHECK(overlaps(box1, Vec2(5.0f, 5.0f)));

        CHECK(contains(box1, Vec2(10.0f, 5.0f)));
        CHECK(intersect(box1, Vec2(10.0f, 5.0f)));
        CHECK_FALSE(overlaps(box1, Vec2(10.0f, 5.0f)));

        CHECK_FALSE(contains(box1, Vec2(15.0f, 5.0f)));
        CHECK_FALSE(intersect(box1, Vec2(15.0f, 5.0f)));
        CHECK_FALSE(overlaps(box1, Vec2(15.0f, 5.0f)));
    }
}

TEST_CASE("CircleShape Queries and Factories", "[geometry][circle]")
{
    CircleShape c1{ Vec2(0.0f, 0.0f), 5.0f };
    CircleShape c2{ Vec2(6.0f, 0.0f), 3.0f };
    CircleShape c3{ Vec2(20.0f, 0.0f), 2.0f };
    CircleShape inner{ Vec2(1.0f, 0.0f), 2.0f };

    SECTION("Factories")
    {
        CircleShape from_rect =
            getCircleShape(getRectShape(Vec2(0.0f, 0.0f), Vec2(10.0f, 10.0f)));
        CHECK(from_rect.center == Vec2(5.0f, 5.0f));
        CHECK(from_rect.radius == 5.0f);

        CircleShape from_wide_rect =
            getCircleShape(getRectShape(Vec2(0.0f, 0.0f), Vec2(20.0f, 10.0f)));
        CHECK(from_wide_rect.center == Vec2(10.0f, 5.0f));
        CHECK(from_wide_rect.radius == 5.0f);

        CircleShape from_line =
            getCircleShape(LineShape{ Vec2(0.0f, 0.0f), Vec2(6.0f, 8.0f) });
        CHECK(from_line.center == Vec2(3.0f, 4.0f));
        CHECK_THAT(from_line.radius, WithinAbs(5.0f, 0.0001f));
    }

    SECTION("Circle vs Circle Intersect, Overlaps, and Contains")
    {
        CHECK(intersect(c1, c2));
        CHECK(intersect(c2, c1));
        CHECK(overlaps(c1, c2));
        CHECK(overlaps(c2, c1));

        CHECK_FALSE(intersect(c1, c3));
        CHECK_FALSE(intersect(c3, c1));
        CHECK_FALSE(overlaps(c1, c3));
        CHECK_FALSE(overlaps(c3, c1));

        CircleShape c_tangent{ Vec2(8.0f, 0.0f), 3.0f };
        CHECK(intersect(c1, c_tangent));
        CHECK(intersect(c_tangent, c1));
        CHECK_FALSE(overlaps(c1, c_tangent));
        CHECK_FALSE(overlaps(c_tangent, c1));

        CHECK(contains(c1, inner));
        CHECK_FALSE(contains(inner, c1));
        CHECK_FALSE(contains(c1, c2));
    }

    SECTION("Circle vs Point Containment, Intersect, and Overlaps")
    {
        CHECK(contains(c1, Vec2(0.0f, 0.0f)));
        CHECK(intersect(c1, Vec2(0.0f, 0.0f)));
        CHECK(overlaps(c1, Vec2(0.0f, 0.0f)));

        CHECK(contains(c1, Vec2(3.0f, 3.0f)));
        CHECK(intersect(c1, Vec2(3.0f, 3.0f)));
        CHECK(overlaps(c1, Vec2(3.0f, 3.0f)));

        // On boundary
        CHECK(contains(c1, Vec2(5.0f, 0.0f)));
        CHECK(intersect(c1, Vec2(5.0f, 0.0f)));
        CHECK_FALSE(overlaps(c1, Vec2(5.0f, 0.0f)));

        // Outside
        CHECK_FALSE(contains(c1, Vec2(5.1f, 0.0f)));
        CHECK_FALSE(intersect(c1, Vec2(5.1f, 0.0f)));
        CHECK_FALSE(overlaps(c1, Vec2(5.1f, 0.0f)));
    }

    SECTION("Circle vs Rect Intersect, Overlaps, and Contains")
    {
        RectShape inside_box =
            getRectShape(Vec2(-3.0f, -3.0f), Vec2(6.0f, 6.0f));
        RectShape inscribed_box =
            getRectShape(Vec2(-3.0f, -4.0f), Vec2(6.0f, 8.0f));
        RectShape box = getRectShape(Vec2(3.0f, -2.0f), Vec2(4.0f, 4.0f));
        RectShape far_box = getRectShape(Vec2(10.0f, 10.0f), Vec2(2.0f, 2.0f));
        RectShape tangent_box =
            getRectShape(Vec2(5.0f, -2.0f), Vec2(4.0f, 4.0f));

        CHECK(contains(c1, inside_box));
        CHECK(contains(c1, inscribed_box));
        CHECK_FALSE(contains(c1, box));
        CHECK_FALSE(contains(c1, far_box));

        CHECK(intersect(c1, box));
        CHECK(overlaps(c1, box));
        CHECK(intersect(box, c1));
        CHECK(overlaps(box, c1));

        CHECK_FALSE(intersect(c1, far_box));
        CHECK_FALSE(overlaps(c1, far_box));
        CHECK_FALSE(intersect(far_box, c1));
        CHECK_FALSE(overlaps(far_box, c1));

        CHECK(intersect(c1, tangent_box));
        CHECK_FALSE(overlaps(c1, tangent_box));
        CHECK(intersect(tangent_box, c1));
        CHECK_FALSE(overlaps(tangent_box, c1));
    }

    SECTION("Circle vs Line Intersect, Overlaps, and Contains")
    {
        LineShape line_inside{ Vec2(-3.0f, 0.0f), Vec2(3.0f, 4.0f) };
        LineShape line_thru{ Vec2(-10.0f, 0.0f), Vec2(10.0f, 0.0f) };
        LineShape line_tangent{ Vec2(-10.0f, 5.0f), Vec2(10.0f, 5.0f) };
        LineShape line_miss{ Vec2(-10.0f, 6.0f), Vec2(10.0f, 6.0f) };
        LineShape point_tangent{ Vec2(5.0f, 0.0f), Vec2(5.0f, 0.0f) };
        LineShape point_inside{ Vec2(2.0f, 0.0f), Vec2(2.0f, 0.0f) };

        CHECK(contains(c1, line_inside));
        CHECK(intersect(c1, line_inside));
        CHECK(overlaps(c1, line_inside));

        CHECK_FALSE(contains(c1, line_thru));
        CHECK(intersect(c1, line_thru));
        CHECK(overlaps(c1, line_thru));

        CHECK_FALSE(contains(c1, line_tangent));
        CHECK(intersect(c1, line_tangent));
        CHECK_FALSE(overlaps(c1, line_tangent));

        CHECK_FALSE(contains(c1, line_miss));
        CHECK_FALSE(intersect(c1, line_miss));
        CHECK_FALSE(overlaps(c1, line_miss));

        CHECK(contains(c1, point_tangent));
        CHECK(intersect(c1, point_tangent));
        CHECK_FALSE(overlaps(c1, point_tangent));

        CHECK(contains(c1, point_inside));
        CHECK(intersect(c1, point_inside));
        CHECK(overlaps(c1, point_inside));
    }
}

TEST_CASE("LineShape Queries", "[geometry][line]")
{
    LineShape base{ Vec2(0.0f, 0.0f), Vec2(10.0f, 0.0f) };

    SECTION("Line vs Point Containment, Intersect, and Overlaps")
    {
        CHECK(contains(base, Vec2(5.0f, 0.0f)));
        CHECK(intersect(base, Vec2(5.0f, 0.0f)));
        CHECK(overlaps(base, Vec2(5.0f, 0.0f)));

        // Endpoints: contained & intersecting, not strictly overlapping
        CHECK(contains(base, Vec2(0.0f, 0.0f)));
        CHECK(intersect(base, Vec2(0.0f, 0.0f)));
        CHECK_FALSE(overlaps(base, Vec2(0.0f, 0.0f)));

        CHECK(contains(base, Vec2(10.0f, 0.0f)));
        CHECK(intersect(base, Vec2(10.0f, 0.0f)));
        CHECK_FALSE(overlaps(base, Vec2(10.0f, 0.0f)));

        // Outside segment
        CHECK_FALSE(contains(base, Vec2(5.0f, 1.0f)));
        CHECK_FALSE(intersect(base, Vec2(5.0f, 1.0f)));
        CHECK_FALSE(overlaps(base, Vec2(5.0f, 1.0f)));

        CHECK_FALSE(contains(base, Vec2(12.0f, 0.0f)));
        CHECK_FALSE(intersect(base, Vec2(12.0f, 0.0f)));
        CHECK_FALSE(overlaps(base, Vec2(12.0f, 0.0f)));

        // Degenerate point segment
        LineShape deg{ Vec2(3.0f, 4.0f), Vec2(3.0f, 4.0f) };
        CHECK(contains(deg, Vec2(3.0f, 4.0f)));
        CHECK(intersect(deg, Vec2(3.0f, 4.0f)));
        CHECK_FALSE(overlaps(deg, Vec2(3.0f, 4.0f)));
        CHECK_FALSE(contains(deg, Vec2(4.0f, 4.0f)));
    }

    SECTION("Line vs Line Intersect, Overlaps, and Contains")
    {
        // Proper crossing
        LineShape crossing{ Vec2(5.0f, -5.0f), Vec2(5.0f, 5.0f) };
        CHECK(intersect(base, crossing));
        CHECK(overlaps(base, crossing));
        CHECK_FALSE(contains(base, crossing));

        // T-junction at interior point
        LineShape t_junction{ Vec2(5.0f, 0.0f), Vec2(5.0f, 5.0f) };
        CHECK(intersect(base, t_junction));
        CHECK_FALSE(overlaps(base, t_junction));

        // Shared endpoint corner
        LineShape corner{ Vec2(10.0f, 0.0f), Vec2(10.0f, 5.0f) };
        CHECK(intersect(base, corner));
        CHECK_FALSE(overlaps(base, corner));

        // Collinear sub-segment (contained)
        LineShape sub{ Vec2(2.0f, 0.0f), Vec2(8.0f, 0.0f) };
        CHECK(intersect(base, sub));
        CHECK(overlaps(base, sub));
        CHECK(contains(base, sub));
        CHECK_FALSE(contains(sub, base));

        // Collinear partial overlap
        LineShape partial{ Vec2(5.0f, 0.0f), Vec2(15.0f, 0.0f) };
        CHECK(intersect(base, partial));
        CHECK(overlaps(base, partial));
        CHECK_FALSE(contains(base, partial));

        // Collinear touching at endpoint
        LineShape col_touch{ Vec2(10.0f, 0.0f), Vec2(20.0f, 0.0f) };
        CHECK(intersect(base, col_touch));
        CHECK_FALSE(overlaps(base, col_touch));

        // Collinear disjoint & parallel disjoint
        LineShape col_miss{ Vec2(12.0f, 0.0f), Vec2(20.0f, 0.0f) };
        LineShape parallel{ Vec2(0.0f, 3.0f), Vec2(10.0f, 3.0f) };
        CHECK_FALSE(intersect(base, col_miss));
        CHECK_FALSE(overlaps(base, col_miss));
        CHECK_FALSE(intersect(base, parallel));
        CHECK_FALSE(overlaps(base, parallel));
    }

    SECTION("Line vs Rect and Circle Symmetry")
    {
        RectShape box = getRectShape(Vec2(4.0f, -2.0f), Vec2(4.0f, 4.0f));
        RectShape tangent_box =
            getRectShape(Vec2(10.0f, -2.0f), Vec2(4.0f, 4.0f));
        RectShape far_box = getRectShape(Vec2(20.0f, 20.0f), Vec2(2.0f, 2.0f));

        CHECK(intersect(base, box));
        CHECK(overlaps(base, box));
        CHECK(intersect(base, tangent_box));
        CHECK_FALSE(overlaps(base, tangent_box));
        CHECK_FALSE(intersect(base, far_box));
        CHECK_FALSE(overlaps(base, far_box));

        CircleShape hit_circle{ Vec2(5.0f, 1.0f), 2.0f };
        CircleShape tangent_circle{ Vec2(5.0f, 2.0f), 2.0f };
        CircleShape far_circle{ Vec2(5.0f, 10.0f), 2.0f };

        CHECK(intersect(base, hit_circle));
        CHECK(overlaps(base, hit_circle));
        CHECK(intersect(base, tangent_circle));
        CHECK_FALSE(overlaps(base, tangent_circle));
        CHECK_FALSE(intersect(base, far_circle));
        CHECK_FALSE(overlaps(base, far_circle));
    }
}
