#include <complex>
#include <limits>

#include <phy_engine/model/models/controller/dpdt_switch.h>
#include <phy_engine/model/models/controller/spdt_switch.h>

namespace
{
    using ::phy_engine::MNA::MNA;
    using ::phy_engine::model::node_t;
    using ::phy_engine::model::variant;
    using ::phy_engine::model::variant_type;

    bool is_zero(::std::complex<double> const& value) { return value == ::std::complex<double>{}; }
}

int main()
{
    constexpr double r_open = 1234.0;
    variant nan_position{};
    nan_position.type = variant_type::d;
    nan_position.d = ::std::numeric_limits<double>::quiet_NaN();

    ::phy_engine::model::spdt_switch spdt{};
    if(::phy_engine::model::set_attribute_define(::phy_engine::model::model_reserve_type<::phy_engine::model::spdt_switch>, spdt, 0, nan_position)) { return 1; }

    node_t spdt_common{}, spdt_no{}, spdt_nc{};
    spdt_common.node_index = 0;
    spdt_no.node_index = 1;
    spdt_nc.node_index = 2;
    spdt.pins[0].nodes = &spdt_common;
    spdt.pins[1].nodes = &spdt_no;
    spdt.pins[2].nodes = &spdt_nc;
    spdt.branches[0].index = 0;
    spdt.branches[1].index = 1;
    MNA spdt_mna{3, 2};
    spdt_mna.r_open = r_open;

    // Open contacts have no incidence terms and constrain their branch current.
    if(!::phy_engine::model::iterate_dc_define(::phy_engine::model::model_reserve_type<::phy_engine::model::spdt_switch>, spdt, spdt_mna)) { return 2; }
    for(::std::size_t branch{}; branch < 2; ++branch)
    {
        if(spdt_mna.D_ref(branch, branch) != -r_open) { return 3; }
        for(::std::size_t node{}; node < 3; ++node)
        {
            if(!is_zero(spdt_mna.B_ref(node, branch)) || !is_zero(spdt_mna.C_ref(branch, node))) { return 4; }
        }
    }

    // A valid closed contact retains the normal incidence equation.
    spdt.position = 1;
    spdt_mna.clear();
    if(!::phy_engine::model::iterate_dc_define(::phy_engine::model::model_reserve_type<::phy_engine::model::spdt_switch>, spdt, spdt_mna)) { return 5; }
    if(spdt_mna.B_ref(0, 0) != 1.0 || spdt_mna.B_ref(1, 0) != -1.0 ||
       spdt_mna.C_ref(0, 0) != 1.0 || spdt_mna.C_ref(0, 1) != -1.0 || spdt_mna.D_ref(0, 0) != 0.0) { return 6; }

    // A closed switch whose endpoints alias is electrically a shorted branch,
    // so avoid writing conflicting +/- incidence entries to the same cell.
    node_t spdt_alias{};
    spdt_alias.node_index = 0;
    spdt.pins[1].nodes = &spdt_alias;
    spdt_mna.clear();
    if(!::phy_engine::model::iterate_dc_define(::phy_engine::model::model_reserve_type<::phy_engine::model::spdt_switch>, spdt, spdt_mna)) { return 7; }
    if(!is_zero(spdt_mna.B_ref(0, 0)) || !is_zero(spdt_mna.C_ref(0, 0)) || spdt_mna.D_ref(0, 0) != -r_open) { return 8; }

    // Selecting an unconnected NC contact still leaves a nonsingular branch.
    spdt.position = 2;
    spdt.pins[2].nodes = nullptr;
    spdt_mna.clear();
    if(!::phy_engine::model::iterate_dc_define(::phy_engine::model::model_reserve_type<::phy_engine::model::spdt_switch>, spdt, spdt_mna)) { return 9; }
    if(!is_zero(spdt_mna.B_ref(0, 1)) || !is_zero(spdt_mna.C_ref(1, 0)) || spdt_mna.D_ref(1, 1) != -r_open) { return 10; }

    ::phy_engine::model::dpdt_switch dpdt{};
    if(::phy_engine::model::set_attribute_define(::phy_engine::model::model_reserve_type<::phy_engine::model::dpdt_switch>, dpdt, 0, nan_position)) { return 11; }
    node_t dpdt_common{}, dpdt_nc{};
    dpdt_common.node_index = 0;
    dpdt_nc.node_index = 1;
    dpdt.pins[0].nodes = &dpdt_common;
    dpdt.pins[2].nodes = &dpdt_nc;
    for(::std::size_t branch{}; branch < 4; ++branch) { dpdt.branches[branch].index = branch; }
    MNA dpdt_mna{2, 4};
    dpdt_mna.r_open = r_open;
    dpdt.position = 1;  // NO selected but unconnected; the second pole is empty.
    if(!::phy_engine::model::iterate_dc_define(::phy_engine::model::model_reserve_type<::phy_engine::model::dpdt_switch>, dpdt, dpdt_mna)) { return 12; }
    for(::std::size_t branch{}; branch < 4; ++branch)
    {
        if(dpdt_mna.D_ref(branch, branch) != -r_open) { return 13; }
        for(::std::size_t node{}; node < 2; ++node)
        {
            if(!is_zero(dpdt_mna.B_ref(node, branch)) || !is_zero(dpdt_mna.C_ref(branch, node))) { return 14; }
        }
    }

    return 0;
}
