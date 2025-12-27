function [p] = pulse_gen(samples,width)
% ---- PULSE_GEN ----
% Generates a pulse train with an specific duration and pulse width
%
% ---- ARGUMENTS ----
% 1) samples: Number of samples (duration) to generate.
% 2) width: Number of samples to keep pulses up (=1) and down (=-1).
%
% ---- RETURNS ----
% 1) p: The generated pulsed signal.

    p = zeros(samples,1);
    for i=[1:width:samples]
        if i == 1
            p(i:i+width) = 1;
        elseif mod((i-1) / width, 2)
            p(i:i+width) = -1;
        else
            p(i:i+width) = 1;
        end
    end
    p = p(1:samples);
end