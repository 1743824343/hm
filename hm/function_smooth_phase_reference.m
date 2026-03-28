function [reference, dot_reference, ddot_reference] = function_smooth_phase_reference(local_time, duration, start_pose, end_pose)
    if duration <= 0
        reference = end_pose;
        dot_reference = zeros(3, 1);
        ddot_reference = zeros(3, 1);
        return;
    end

    sigma = min(max(local_time / duration, 0), 1);
    blend = 10 * sigma^3 - 15 * sigma^4 + 6 * sigma^5;
    blend_dot = (30 * sigma^2 - 60 * sigma^3 + 30 * sigma^4) / duration;
    blend_ddot = (60 * sigma - 180 * sigma^2 + 120 * sigma^3) / (duration^2);

    delta = end_pose - start_pose;
    delta(3) = function_wrap_to_pi(delta(3));

    reference = start_pose + delta * blend;
    reference(3) = function_wrap_to_pi(reference(3));
    dot_reference = delta * blend_dot;
    ddot_reference = delta * blend_ddot;
end
