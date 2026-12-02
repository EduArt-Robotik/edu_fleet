#include <catch2/catch_all.hpp>

#include <algorithm>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_tostring.hpp> // Required for StringMaker and vector support
#include <functional>
#include <set>
#include <utility>
#include <vector>
#include <algorithm>

#include "edu_fleet/mecanum_path_controller/costmap_handler.hpp"

// The template is defined in the implementation file rather than the header.
#include "../../src/plugin/mecanum_path_controller/costmap_handler.cpp"

class test_CostmapHandler : public edu_fleet::mecanum_path_controller::CostmapHandler
{
public:
    using CostmapHandler::CostmapHandler;
    using CostmapHandler::findMaxCost;

    void supercoverLine(int x0, int y0, int x1, int y1,
        std::function<bool(int, int)> visit)
    {
        CostmapHandler::supercoverLine(x0, y0, x1, y1, std::move(visit));
    }
};

using Cell = std::pair<int, int>;

namespace Catch {
    template<>
    struct StringMaker<Cell> {
        static std::string convert(const Cell& c) {
            return "(" + std::to_string(c.first) + ", " + std::to_string(c.second) + ")";
        }
    };
}

bool containsOnlyValidPoints(const std::vector<Cell>& points, const std::vector<Cell>& validPoints)
{
    const std::set<Cell> validCells(validPoints.begin(), validPoints.end());
    return std::all_of(points.begin(), points.end(), [&](const Cell& point) {
        return validCells.find(point) != validCells.end();
    });
}

geometry_msgs::msg::Point point(double x, double y)
{
    geometry_msgs::msg::Point result;
    result.x = x;
    result.y = y;
    return result;
}

TEST_CASE("containsOnlyValidPoints checks membership independently of order",
    "[costmap_handler]")
{
    const std::vector<Cell> valid{{1, 2}, {3, 4}, {1, 2}};

    // return true if all points are in valid set
    CHECK(containsOnlyValidPoints({{3, 4}, {1, 2}, {3, 4}}, valid));
    // return false if a point is not in valid set
    CHECK_FALSE(containsOnlyValidPoints({{1, 2}, {2, 1}}, valid));
    CHECK_FALSE(containsOnlyValidPoints({{1, 2}}, {}));
    // no points -> always return true
    CHECK(containsOnlyValidPoints({}, valid));
    CHECK(containsOnlyValidPoints({}, {}));
}

TEST_CASE("findMaxCost reads one cell and updates the maximum", "[costmap_handler]")
{
    nav2_costmap_2d::Costmap2D costmap(4, 3, 1.0, 0.0, 0.0, 0);
    test_CostmapHandler handler(costmap);
    costmap.setCost(1, 1, 42);
    costmap.setCost(2, 1, nav2_costmap_2d::LETHAL_OBSTACLE);

    SECTION("a higher cell cost replaces the supplied maximum")
    {
        unsigned char maximum = 10;
        CHECK(handler.findMaxCost(1, 1, maximum)); // returns true as the maximum is no lethal obstacle
        CHECK(maximum == 42);
    }
    SECTION("a lower or equal cell cost preserves the supplied maximum")
    {
        unsigned char maximum = 43;
        CHECK(handler.findMaxCost(1, 1, maximum));// returns true as the maximum is no lethal obstacle
        CHECK(maximum == 43);
        maximum = 42;
        CHECK(handler.findMaxCost(1, 1, maximum)); // returns true as the maximum is no lethal obstacle
        CHECK(maximum == 42);
    }
    SECTION("lethal status depends on the resulting maximum")
    {
        unsigned char maximum = 0;
        CHECK(handler.findMaxCost(2, 1, maximum));
        CHECK(maximum == nav2_costmap_2d::LETHAL_OBSTACLE);
        CHECK(handler.findMaxCost(1, 1, maximum));
        CHECK(maximum == nav2_costmap_2d::LETHAL_OBSTACLE);
        costmap.setCost(3, 2, nav2_costmap_2d::NO_INFORMATION);
        CHECK_FALSE(handler.findMaxCost(3, 2, maximum));
        CHECK(maximum == nav2_costmap_2d::NO_INFORMATION);
    }
    SECTION("the cost immediately below lethal is not lethal")
    {
        costmap.setCost(0, 0, nav2_costmap_2d::LETHAL_OBSTACLE - 1);
        unsigned char maximum = 0;
        CHECK(handler.findMaxCost(0, 0, maximum));
        CHECK(maximum == nav2_costmap_2d::LETHAL_OBSTACLE - 1);
    }
}

TEST_CASE("supercoverLine", "[costmap_handler]")
{
    nav2_costmap_2d::Costmap2D costmap(10, 10, 1.0, 0.0, 0.0, 0);
    test_CostmapHandler handler(costmap);
    // convert from world to map with floor(world coordinate): 1.5 world -> 1 map
    std::vector<Cell> visited_cells;


    SECTION("start and end in the same cell")
    {
        visited_cells.clear();
        handler.supercoverLine(1, 1, 1, 1, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{1, 1}}));
    }
    SECTION("straight horizontal line left to right")
    {
        visited_cells.clear();
        handler.supercoverLine(0, 0, 3, 0, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{0, 0}, {1, 0}, {2, 0}, {3, 0}}));
    }
    SECTION("straight horizontal line right to left")
    {
        visited_cells.clear();
        handler.supercoverLine(3, 0, 0, 0, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{3, 0}, {2, 0}, {1, 0}, {0, 0}}));
    }
    SECTION("straight vertical line bottom to top")
    {
        visited_cells.clear();
        handler.supercoverLine(0, 0, 0, 3, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{0, 0}, {0, 1}, {0, 2}, {0, 3}}));
    }
    SECTION("straight vertical line top to bottom")
    {
        visited_cells.clear();
        handler.supercoverLine(0, 3, 0, 0, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{0, 3}, {0, 2}, {0, 1}, {0, 0}}));
    }
    SECTION("diagonal bl -> tr")
    {
        visited_cells.clear();
        handler.supercoverLine(0, 0, 3, 3, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{0, 0}, {1, 0}, {0, 1}, {1, 1},{2, 1}, {1, 2}, {2, 2},{3, 2}, {2, 3}, {3, 3}}));
    }
    SECTION("diagonal tr -> bl")
    {
        visited_cells.clear();
        handler.supercoverLine(3, 3, 0, 0, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{0, 0}, {1, 0}, {0, 1}, {1, 1},{2, 1}, {1, 2}, {2, 2},{3, 2}, {2, 3}, {3, 3}}));
    }
    SECTION("diagonal tl -> br")
    {
        visited_cells.clear();
        handler.supercoverLine(0, 3, 3, 0, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{0,3},{1,3},{0,2},{1,2},{2,2},{1,1},{2,1},{3,1},{2,0},{3,0}}));
    }
    SECTION("diagonal br -> tl")
    {
        visited_cells.clear();
        handler.supercoverLine(3, 0, 0, 3, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CHECK(containsOnlyValidPoints(visited_cells, {{0,3},{1,3},{0,2},{1,2},{2,2},{1,1},{2,1},{3,1},{2,0},{3,0}}));
    }
    SECTION("bl -> tr random angle")
    {
        visited_cells.clear();
        handler.supercoverLine(1, 1, 4, 2, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CAPTURE(visited_cells);
        CHECK(containsOnlyValidPoints(visited_cells, {{1,1},{2,1},{2,2}, {3,1}, {3,2}, {4,2}}));
    }
    SECTION("tr -> bl random angle")
    {
        visited_cells.clear();
        handler.supercoverLine(5, 5, 3, 2, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CAPTURE(visited_cells);
        CHECK(containsOnlyValidPoints(visited_cells, {{5,5},{5,4},{4,4},{4,3},{3,3},{3,2}}));
    }
    SECTION("tl -> br random angle")
    {
        visited_cells.clear();
        handler.supercoverLine(3, 7, 6, 3, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CAPTURE(visited_cells);
        CHECK(containsOnlyValidPoints(visited_cells, {{3,7},{3,6},{4,6},{4,5},{5,5},{5,4},{6,4},{6,3}}));
    }
    SECTION("br -> tl random angle")
    {
        visited_cells.clear();
        handler.supercoverLine(5, 4, 0, 5, [&](int x, int y) {
            visited_cells.push_back({x, y});
            return true;
        });
        CAPTURE(visited_cells);
        CHECK(containsOnlyValidPoints(visited_cells, {{5,4},{4,4},{3,4}, {3,5}, {2,5}, {1,5}, {0,5}, {2,4}}));
    }
}

TEST_CASE("supercoverLine stops when the callback requests it", "[costmap_handler]")
{
    nav2_costmap_2d::Costmap2D costmap(5, 5, 1.0, 0.0, 0.0, 0);
    test_CostmapHandler handler(costmap);

    SECTION("the first cell can stop traversal")
    {
        std::vector<Cell> visited;
        handler.supercoverLine(0, 0, 4, 0, [&](int x, int y) {
            visited.emplace_back(x, y);
            return false;
        });
        CHECK(visited.size() == 1);
    }
    SECTION("a corner-adjacent cell can stop traversal")
    {
        std::vector<Cell> visited;
        handler.supercoverLine(0, 0, 2, 2, [&](int x, int y) {
            visited.emplace_back(x, y);
            return visited.size() < 2;
        });
        CHECK(visited == std::vector<Cell>{{0, 0}, {1, 0}});
    }
}

TEST_CASE("checkSegment handles bounds and cost thresholds", "[costmap_handler]")
{
    nav2_costmap_2d::Costmap2D costmap(5, 5, 0.5, -1.0, -1.0, 0);
    test_CostmapHandler handler(costmap);
    const auto start = point(-0.75, -0.75);
    const auto end = point(0.75, -0.75);
    unsigned int mx, my;
    costmap.worldToMap(start.x, start.y, mx, my);

    SECTION("invalid start or end has no collision data")
    {
        for (const auto & outside : {point(-1.01, 0.0), point(1.5, 0.0),
                                     point(0.0, -1.01), point(0.0, 1.5)}) {
            CHECK(handler.checkSegment(outside, end, 100) == 1.0);
            CHECK(handler.checkSegment(start, outside, 100) == 1.0);
        }
    }
    SECTION("clear cells and cells equal to the threshold remain traversable")
    {
        CHECK(handler.checkSegment(start, end, 100) == 1.0);
        costmap.setCost(mx, my, 100);
        CHECK(handler.checkSegment(start, end, 100) == 1.0);
        costmap.setCost(mx, my, 0);
        CHECK(handler.checkSegment(start, end, 0) == 1.0);
    }
    SECTION("cost above the threshold blocks traversal at any point on the segment")
    {
        for (unsigned int x = 0; x <= 3; ++x) {
            CAPTURE(x);
            costmap.setCost(x, 0, 101);
            const double result = handler.checkSegment(start, end, 100);
            CHECK(result == 0.0); // 0 -> not traversable
            costmap.setCost(x, 0, 0);
        }
    }
    SECTION("a lethal cell later in the segment blocks it")
    {
        costmap.setCost(3, 0, nav2_costmap_2d::LETHAL_OBSTACLE);
        CHECK(handler.checkSegment(start, end, 100) == 0.0);
    }
    SECTION("costs outside the segment do not block it")
    {
        costmap.setCost(4, 0, nav2_costmap_2d::LETHAL_OBSTACLE);
        costmap.setCost(2, 1, nav2_costmap_2d::LETHAL_OBSTACLE);
        CHECK(handler.checkSegment(start, end, 100) == 1.0);
    }
    SECTION("corner-touching cells are included")
    {
        costmap.setCost(1, 0, 101);
        CHECK(handler.checkSegment(start, point(0.25, 0.25), 100) == 0.0);
    }
    SECTION("a single-cell segment uses that cell")
    {
        costmap.setCost(0, 0, 101);
        CHECK(handler.checkSegment(start, start, 100) == 0.0);
    }
    SECTION("No information cells block traversal")
    {
        costmap.setCost(0, 0, nav2_costmap_2d::NO_INFORMATION);
        CHECK(handler.checkSegment(start, end, nav2_costmap_2d::LETHAL_OBSTACLE) == 0.0);
    }
}
