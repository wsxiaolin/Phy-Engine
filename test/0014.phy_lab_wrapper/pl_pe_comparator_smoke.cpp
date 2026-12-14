#include <phy_engine/phy_lab_wrapper/pe_sim.h>

#include "../../src/dll_main.cpp"

#include <cassert>

int main()
{
    using namespace phy_engine::phy_lab_wrapper;

    auto ex = experiment::create(experiment_type::circuit);
    ex.entitle("pl_pe_comparator_smoke");

    auto default_comparator = ex.add_circuit_element("Comparator", position{0.0, 0.0, 0.0});
    auto configured_comparator = ex.add_circuit_element("Comparator", position{1.0, 0.0, 0.0});
    ex.get_element(configured_comparator).data()["Properties"]["Ll"] = 0.25;
    ex.get_element(configured_comparator).data()["Properties"]["Hl"] = 4.5;

    auto c = pe::circuit::build_from(ex);
    assert(c.comp_size() == 2);
}
