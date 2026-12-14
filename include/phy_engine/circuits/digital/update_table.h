#pragma once
#include <cstdint>
#include <set>

#include "../../model/node/node.h"

namespace phy_engine::digital
{
    struct digital_node_update_state
    {
        ::phy_engine::model::node_t* node{};
        ::phy_engine::model::digital_node_statement_t update_statement{};
    };

    struct digital_node_update_table
    {
        // Nodes that must be processed every digital tick (e.g. hybrid analog/digital nodes).
        ::std::set<::phy_engine::model::node_t*> always_tables{};

        // Pending nodes scheduled for update in the current tick.
        ::std::set<::phy_engine::model::node_t*> tables{};
    };

    struct analog_node_drive_t
    {
        double voltage{};
        ::phy_engine::model::node_t* node{};
    };

    struct need_operate_analog_node_t
    {
        using additional_drive_t = analog_node_drive_t;

        double voltage{};
        ::phy_engine::model::node_t* need_to_operate_analog_node{};
        additional_drive_t additional_drives[7]{};
        ::std::uint8_t additional_drive_count{};

        constexpr void add(double drive_voltage, ::phy_engine::model::node_t* node) noexcept
        {
            if(node == nullptr) { return; }
            if(need_to_operate_analog_node == nullptr)
            {
                voltage = drive_voltage;
                need_to_operate_analog_node = node;
                return;
            }
            if(additional_drive_count < 7)
            {
                additional_drives[additional_drive_count++] = {drive_voltage, node};
            }
        }
    };
}  // namespace phy_engine::digital
