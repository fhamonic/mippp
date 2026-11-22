#include "dumb_lp.hpp"

using namespace mippp;

#include "test_suites/all.hpp"

struct dumb_lp_test : public model_test<clp_api, dumb_lp> {
    static void SetUpTestSuite() { construct_api("CLP"); }
};
INSTANTIATE_TEST(Dumb, LpModelTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, EnumerableEntitiesTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, ReadableObjectiveTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, ModifiableObjectiveTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, ReadableVariablesBoundsTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, ModifiableVariablesBoundsTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, NamedVariablesTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, ReadableConstraintsTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, ReadableConstraintBoundsTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, AddColumnTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, RemoveConstraintTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, RemoveVariableTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, DualSolutionTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, LpStatusTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, CuttingStockTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, LpFuzzyTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, VerbosityTest, dumb_lp_test);
INSTANTIATE_TEST(Dumb, IisByDeletionTest, dumb_lp_test);

// no row-bound setters: the filter writes a row through its sense and rhs
static_assert(detail::iis_rows_as_sense_and_rhs<dumb_lp>);
