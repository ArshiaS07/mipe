#include <mipe-io/path.hpp>

#include <mipe-io/file.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <format>
#include <fstream>
#include <iterator>
#include <ranges>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

namespace mipe {
namespace {

using Words = std::vector<std::string>;

/// A line about sections.
struct Mark {
    std::string name;  ///< of the section that begins here, or none
    std::size_t row;   ///< the waypoint after it
};

Words split(const std::string& line) {
    std::istringstream words(line);
    return {std::istream_iterator<std::string>(words), {}};
}

double number(const std::string& word) {
    double value = 0;
    const char* const end = word.data() + word.size();
    const auto [rest, error] = std::from_chars(word.data(), end, value);
    if (error != std::errc{} || rest != end || !std::isfinite(value)) {
        throw std::runtime_error(std::format("\"{}\" is no number", word));
    }
    return value;
}

Stamped<SE3d> waypoint(const Words& words) {
    if (words.size() != 8) {
        throw std::runtime_error("a waypoint has eight numbers: time x y z qx qy qz qw");
    }
    const auto x = words | std::views::transform(number) | std::ranges::to<std::vector>();
    return {Time(std::chrono::round<Duration>(Seconds(x[0]))),
            {rotation(std::span(x).last<4>()), Eigen::Vector3d(&x[1])}};
}

/// A section goes from the first waypoint after its line to the first one after the next line about
/// sections, or to the last one of the path.
std::vector<Section> sections(std::vector<Mark> marks,
                              const std::vector<Stamped<SE3d>>& waypoints) {
    marks.push_back({.name = "", .row = waypoints.size()});
    const auto time = [&](const Mark& mark) {
        return waypoints[std::min(mark.row, waypoints.size() - 1)].time;
    };
    std::vector<Section> found;
    for (const auto& [mark, next] : marks | std::views::pairwise) {
        if (!mark.name.empty()) {
            found.push_back({.name = mark.name, .start = time(mark), .end = time(next)});
        }
    }
    return found;
}

}  // namespace

Path read_path(const std::filesystem::path& file) {
    std::ifstream stream(file);
    if (!stream) {
        throw wrong(file, "it cannot be read");
    }
    std::vector<Stamped<SE3d>> waypoints;
    std::vector<Mark> marks;
    std::string line;
    for (int count = 1; std::getline(stream, line); ++count) {
        const Words words = split(line);
        if (words.size() > 1 && words[0] == "#" && words[1] == "section") {
            marks.push_back({.name = words | std::views::drop(2) | std::views::join_with(' ') |
                                     std::ranges::to<std::string>(),
                             .row = waypoints.size()});
        } else if (!words.empty() && !words[0].starts_with('#')) {
            try {
                const Stamped<SE3d> next = waypoint(words);
                if (!waypoints.empty() && next.time <= waypoints.back().time) {
                    throw std::runtime_error(
                        "the time is not later than that of the waypoint before");
                }
                waypoints.push_back(next);
            } catch (const std::runtime_error& error) {
                throw std::runtime_error(
                    std::format("{}, line {}: {}", file.string(), count, error.what()));
            }
        }
    }
    if (waypoints.empty()) {
        throw wrong(file, "there is no waypoint in it");
    }
    std::vector<Section> found = sections(std::move(marks), waypoints);
    return {.flange = std::move(waypoints), .sections = std::move(found)};
}

}  // namespace mipe
