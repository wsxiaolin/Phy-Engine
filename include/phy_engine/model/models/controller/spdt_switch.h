#pragma once

#include <cstdint>
#include <fast_io/fast_io_dsal/string_view.h>
#include "../../model_refs/base.h"

namespace phy_engine::model
{
    struct spdt_switch
    {
        inline static constexpr ::fast_io::u8string_view model_name{u8"SPDT Switch"};
        inline static constexpr ::phy_engine::model::model_device_type device_type{::phy_engine::model::model_device_type::linear};
        inline static constexpr ::fast_io::u8string_view identification_name{u8"SPDT"};

        // 0=open, 1=COM-NO, 2=COM-NC
        ::std::uint8_t position{};
        ::phy_engine::model::pin pins[3]{{{u8"COM"}}, {{u8"NO"}}, {{u8"NC"}}};
        ::phy_engine::model::branch branches[2]{};
    };

    static_assert(::phy_engine::model::model<spdt_switch>);

    inline constexpr bool set_attribute_define(::phy_engine::model::model_reserve_type_t<spdt_switch>, spdt_switch& s, ::std::size_t n, ::phy_engine::model::variant vi) noexcept
    {
        if(n != 0 || vi.type != ::phy_engine::model::variant_type::d || vi.d != vi.d || vi.d < 0.0 || vi.d > 2.0) [[unlikely]] { return false; }
        s.position = static_cast<::std::uint8_t>(vi.d);
        return true;
    }

    inline constexpr ::phy_engine::model::variant get_attribute_define(::phy_engine::model::model_reserve_type_t<spdt_switch>, spdt_switch const& s, ::std::size_t n) noexcept
    {
        return n == 0 ? ::phy_engine::model::variant{.d{static_cast<double>(s.position)}, .type{::phy_engine::model::variant_type::d}} : ::phy_engine::model::variant{};
    }

    inline constexpr ::fast_io::u8string_view get_attribute_name_define(::phy_engine::model::model_reserve_type_t<spdt_switch>, ::std::size_t n) noexcept
    {
        return n == 0 ? ::fast_io::u8string_view{u8"Position"} : ::fast_io::u8string_view{};
    }

    inline constexpr bool iterate_dc_define(::phy_engine::model::model_reserve_type_t<spdt_switch>, spdt_switch const& s, ::phy_engine::MNA::MNA& mna) noexcept
    {
        auto stamp = [&](::std::size_t branch, ::std::size_t pin, bool closed) constexpr noexcept {
            auto* common = s.pins[0].nodes;
            auto* contact = s.pins[pin].nodes;
            auto const k = s.branches[branch].index;
            auto const open_diagonal = mna.r_open > 0.0 ? -mna.r_open : -1e12;

            // MNA values are cleared before each stamp, so isolated branches need only their current constraint.
            bool const same_node = common != nullptr && contact != nullptr && (common == contact || common->node_index == contact->node_index);
            if(!closed || common == nullptr || contact == nullptr || same_node)
            {
                mna.D_ref(k, k) = open_diagonal;
                return;
            }

            mna.B_ref(common->node_index, k) = 1.0;
            mna.B_ref(contact->node_index, k) = -1.0;
            mna.C_ref(k, common->node_index) = 1.0;
            mna.C_ref(k, contact->node_index) = -1.0;
            mna.D_ref(k, k) = 0.0;
        };
        stamp(0, 1, s.position == 1);
        stamp(1, 2, s.position == 2);
        return true;
    }

    inline constexpr ::phy_engine::model::pin_view generate_pin_view_define(::phy_engine::model::model_reserve_type_t<spdt_switch>, spdt_switch& s) noexcept { return {s.pins, 3}; }
    inline constexpr ::phy_engine::model::branch_view generate_branch_view_define(::phy_engine::model::model_reserve_type_t<spdt_switch>, spdt_switch& s) noexcept { return {s.branches, 2}; }
}
