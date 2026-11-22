// Does clp_lp's name getter survive reading an entity created before the
// first name? ./probe_wrapper_names <case>
#include <cstdio>
#include <string>

#include "mippp/solvers/clp/all.hpp"

using namespace mippp;
using namespace mippp::operators;

int main(int argc, char ** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    const std::string which = argc > 1 ? argv[1] : "";
    clp_lp model;
    auto x = model.add_variables(3);
    auto c0 = model.add_constraint(x(0) + x(1) >= 1);
    auto c1 = model.add_constraint(x(1) + x(2) >= 1);
    auto c2 = model.add_constraint(x(0) + x(2) >= 1);
    if(which == "var_after_var") {
        model.set_variable_name(x(0), "a");
        std::printf("x0 '%s'\n", model.get_variable_name(x(0)).c_str());
        std::printf("x1 '%s'\n", model.get_variable_name(x(1)).c_str());
    } else if(which == "row_after_var") {
        model.set_variable_name(x(0), "a");
        std::printf("c0 '%s'\n", model.get_constraint_name(c0).c_str());
    } else if(which == "row_after_row") {
        model.set_constraint_name(c0, "a");
        std::printf("c0 '%s'\n", model.get_constraint_name(c0).c_str());
        std::printf("c2 '%s'\n", model.get_constraint_name(c2).c_str());
    } else if(which == "recycled_var") {
        // remove_variable + add_variable renames the recycled column ""
        model.remove_variable(x(1));
        auto y = model.add_variable();
        std::printf("y id %d, name '%s'\n", y.id(),
                    model.get_variable_name(y).c_str());
        std::printf("x2 '%s'\n", model.get_variable_name(x(2)).c_str());
    } else if(which == "named_then_added") {
        model.set_constraint_name(c1, "b");
        auto c3 = model.add_constraint(x(0) <= 5);
        std::printf("c3 '%s'\n", model.get_constraint_name(c3).c_str());
        std::printf("c2 '%s'\n", model.get_constraint_name(c2).c_str());
    }
    (void)c1;
    (void)c2;
    std::printf("done\n");
    return 0;
}
