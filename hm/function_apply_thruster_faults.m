function tau_applied = function_apply_thruster_faults(tau_command, fault_state)
    tau_applied = fault_state.effectiveness .* tau_command + fault_state.bias;
    tau_applied(fault_state.stuck_mask) = fault_state.stuck_value(fault_state.stuck_mask);
end
