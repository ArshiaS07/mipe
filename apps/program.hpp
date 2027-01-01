// What all programs do alike.
#pragma once

#include <mipe/samples/recording.hpp>

#include <CLI/CLI.hpp>

#include <concepts>
#include <exception>
#include <iostream>
#include <ranges>
#include <string>
#include <vector>

namespace mipe {

/// Reads the options of a program and lets it work. Gives back what main has to: 0 if all went
/// well, 1 if the work failed, and 2 if the options make no sense.
int run_program(CLI::App& app, int argc, char** argv, const std::invocable auto& work) {
    try {
        app.parse(argc, argv);
    } catch (const CLI::ParseError& error) {
        return app.exit(error) == 0 ? 0 : 2;  // --help and --version are no mistakes
    }
    try {
        work();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << app.get_name() << ": " << error.what() << '\n';
        return 1;
    }
}

/// The names of all sections, each after a space.
inline std::string names(const std::vector<Section>& sections) {
    return sections |
           std::views::transform([](const Section& section) { return " " + section.name; }) |
           std::views::join | std::ranges::to<std::string>();
}

}  // namespace mipe
