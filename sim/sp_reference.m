function [rp, rv, ra] = sp_reference(ref, t)
% SP_REFERENCE  Reference position, velocity and acceleration at time t.
%
%   ref.type = 'step' : ref.pos0 until ref.t_step, then ref.pos1
%   ref.type = 'path' : ref.points (Nx2, visited in order, ends at the last
%                         point and holds there), ref.seg_time [s per segment],
%                         ref.t_start [s], ref.profile =
%                           'constant' : slide at constant speed
%                           'smooth'   : minimum-jerk slide, stops at each point
%                           'cubic'    : smoothstep slide (as in the Pi code)
%                           'jump'     : setpoint jumps to the next point every
%                                        seg_time (like a chain of step moves)
switch ref.type
    case 'step'
        if t < ref.t_step, rp = ref.pos0; else, rp = ref.pos1; end
        rv = [0 0]; ra = [0 0];
    case 'path'
        Pt = ref.points; nseg = size(Pt,1) - 1; Te = ref.seg_time;
        rv = [0 0]; ra = [0 0];
        if t < ref.t_start
            rp = Pt(1,:);
        elseif t >= ref.t_start + nseg*Te
            rp = Pt(end,:);
        else
            s = t - ref.t_start; m = floor(s/Te); tau = s/Te - m;
            A = Pt(m+1,:); d = Pt(m+2,:) - A;
            switch ref.profile
                case 'jump'
                    rp = Pt(m+2,:);
                case 'cubic'                       % Pi code's smoothstep
                    u   = 3*tau^2 - 2*tau^3;
                    du  = 6*tau*(1 - tau)/Te;
                    ddu = 6*(1 - 2*tau)/Te^2;
                    rp = A + u*d; rv = du*d; ra = ddu*d;
                case 'smooth'
                    u   = 10*tau^3 - 15*tau^4 + 6*tau^5;
                    du  = (30*tau^2 - 60*tau^3 + 30*tau^4)/Te;
                    ddu = (60*tau - 180*tau^2 + 120*tau^3)/Te^2;
                    rp = A + u*d; rv = du*d; ra = ddu*d;
                otherwise
                    rp = A + tau*d; rv = d/Te;
            end
        end
    otherwise
        error('Unknown ref.type "%s"', ref.type);
end
end
