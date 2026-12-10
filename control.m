classdef control
    methods(Static)

function [v, w] = controller_my(x_current, x_desired, X_i2_hat, t, l, v_cmd)
    % Controller for mobile robot with disturbance compensation
    % Inputs:
    %   x_current: current state [x, y, theta]
    %   x_desired: desired state [x_d, y_d, theta_d]
    %   X_i2_hat: estimated disturbance [d_x, d_y]
    % Outputs:
    %   v: linear velocity command
    %   w: angular velocity command
    theta = x_current(3);
    X_current_l = [x_current(1) + l*cos(theta);
                   x_current(2) + l*sin(theta)];
    p_x1 = [0.02, 0.02]';
    p_x2 = [0.02, 0.02]';
    p_x3 = [0.1, 0.1]';
    l_inf = [1, 0.5]';
    lx0 = [2, 2]';
    T_0 = 1;
    p_high_bar = [0.12; 0.12];
    k = [1,1]';
    epsil = [1,1]';

    D = zeros(2,1);
    eta = X_current_l - x_desired';

    p_low_bar = p_x1;
    Lx = l_inf.*(2/pi*atan(lx0.*(t-T_0)+1))/2;

    p_x = (p_high_bar - p_low_bar).*exp(-0.1*t) + p_low_bar;
    z_bar = abs(eta ./ p_x);

    u1 = -k.*sign(eta).*abs(eta).^0.9;
    u2 = -epsil.*sign(eta).*abs(eta).^1.1;
    %u3 = - 0.5 .* z_bar.*eta;


    lo = [0 -2.5]';
    hi = [0.15, 2.5]';
    
    u_max = hi(1);
    u_leader = v_cmd(:);
    persistent xi_memory xi_time xi_vehicle
    if isempty(xi_time) || t < xi_time
        xi_memory = [];
        xi_time = -inf;
        xi_vehicle = 0;
    end
    if t == xi_time
        xi_vehicle = xi_vehicle + 1;
    else
        xi_vehicle = 1;
    end
    xi_time = t;
    if numel(xi_memory) < xi_vehicle
        xi_memory(xi_vehicle) = 1;
    end
    xi_previous = xi_memory(xi_vehicle);

    if any(abs(X_i2_hat(:) - u_leader) > hi) || all(abs(eta ./ p_x) > 0.85)
        xi = 1;
    elseif all(abs(X_i2_hat(:) - u_leader) < hi - 0.03) && all(abs(eta ./ p_x) < 0.65)
        xi = 0;
    else
        xi = xi_previous;
    end
    xi_memory(xi_vehicle) = xi;
    % Log each call: [time, eta_x, eta_y, p_x_x, p_x_y, xi].
    % Reset when simulation time restarts; equal-time calls retain all vehicles.
    global eta_p_history
    if isempty(eta_p_history) || t < eta_p_history(end, 1)
        eta_p_history = zeros(0, 6);
    end
    eta_p_history(end + 1, :) = [t, eta(:)', p_x(:)', xi];

    u = u1 + u2 - X_i2_hat(:) + v_cmd(:);
    if xi == 0
        % Evaluate only when enabled: 0*Inf would otherwise produce NaN.
        u3 = -1./(1-z_bar).*eta;
        u = u + u3;
    end
    u = min(max(u, lo),hi);
    u_vw = [cos(theta), sin(theta);
            -sin(theta)/l, cos(theta)/l]*u;
    u_vw = min(max(u_vw, lo),hi) ;
    v = u_vw(1);
    w = u_vw(2);

end


function [v, w, state, info] = controller_adaptivecontrol(x_current, x_desired, X_i2_hat, t, l, v_cmd, state, output_limits)
    % Wang, Zhang & Dong, IEEE TASE (2025), DOI 10.1109/TASE.2025.3569539.
    % Robot adaptation of EAPPCC: basic PPF (7), SDS (35), SDE (36)-(38),
    % log transform (45)-(48), and first-stage feedback (51).
    % q_dot = b(theta)*[v;w] + d, q = [x;y]+l*[cos(theta);sin(theta)].
    % Known nominal Cartesian drift is zero: no fuzzy approximation needed.
    % The existing X_i2_hat observer supplies d_hat instead of (18),(26).
    % There are no higher strict-feedback stages, DSC filters or terminal
    % auxiliary system (69). This is NOT a reproduction of the full SISO
    % observer/backstepping theorem for the coupled, forward-only robot.
    % output_limits = [xmin xmax; ymin ymax] constrains q, NOT robot center.
    % Supply actual design constraints explicitly; plot limits alone are not
    % physical safety specifications. Pass [] for state at each new run.
    validateattributes(x_current, {'numeric'}, {'vector','numel',3,'real','finite'});
    validateattributes(x_desired, {'numeric'}, {'vector','numel',2,'real','finite'});
    validateattributes(X_i2_hat, {'numeric'}, {'vector','numel',2,'real','finite'});
    validateattributes(v_cmd, {'numeric'}, {'vector','numel',2,'real','finite'});
    validateattributes(t, {'numeric'}, {'scalar','real','finite','nonnegative'});
    validateattributes(l, {'numeric'}, {'scalar','real','finite','positive'});
    validateattributes(output_limits, {'numeric'}, {'size',[2,2],'real','finite'});
    assert(all(output_limits(:,1) < output_limits(:,2)), ...
        'control:adaptiveLimits', 'Each lower output limit must be below its upper limit.');
    x = x_current(:); ref = x_desired(:); ref_dot = v_cmd(:);
    theta = x(3);
    q = x(1:2) + l*[cos(theta); sin(theta)];
    e = q-ref;
    % Robot-scale tuning (not the paper's motor/example-system parameters).
    rho_inf = [0.02; 0.02]; alpha = [0.5; 0.5];
    margin = 0.01;
    psi1 = 5; psi2 = 1; sigma_star = 0.05;
    k1 = [1; 1]; a1 = [5000; 5000];
    if isempty(state)
        state.t0 = t;
        state.last_t = t;
        state.rho0 = max([0.10; 0.10], abs(e)+0.03);
        state.sigma = zeros(2,1);
        state.mismatch = zeros(2,1);
        state.output_limits = output_limits;
    end
    assert(isequal(state.output_limits,output_limits), ...
        'control:adaptiveLimitsChanged', 'Reset state before changing output limits.');
    h = t-state.last_t;
    assert(h >= 0, 'control:adaptiveTime', 'Reset state with [] before restarting time.');
    % Sampled implementation of (35): exact positive integration with the
    % PREVIOUS applied saturation mismatch held over the sample interval.
    % This one-sample delay avoids an algebraic loop through E_dot and u_c.
    decay = exp(-psi1*h);
    state.sigma = decay*state.sigma + psi2/psi1*(1-decay)*state.mismatch;
    sigma_dot = -psi1*state.sigma + psi2*state.mismatch;
    rho = (state.rho0-rho_inf).*exp(-alpha*(t-state.t0))+rho_inf;
    rho_dot = -alpha.*(rho-rho_inf);
    % Symmetric choice of the two basic PPFs in (7).
    eta1 = output_limits(:,2)-ref-rho;
    eta2 = ref-rho-output_limits(:,1);
    eta = min(eta1,eta2)-margin;
    assert(all(eta > 0), 'control:adaptiveInfeasibleEnvelope', ...
        'Basic PPF/reference leaves no positive safe expansion range. Adjust limits or PPF.');
    eta_dot = ref_dot-rho_dot;
    upper_active = eta1 < eta2;
    eta_dot(upper_active) = -ref_dot(upper_active)-rho_dot(upper_active);
    expansion_gain = 20; % Larger expansion for the same sigma; still capped by eta.
    % Equivalent to reducing sigma_star in Eq. (36) by expansion_gain.
    gate = tanh(expansion_gain*state.sigma/(2*sigma_star));
    expansion = eta.*gate;
    % Chain rule includes sigma_dot/sigma_star, omitted in the printed
    % derivative below (48). It follows directly by differentiating (36).
    expansion_dot = eta_dot.*gate + eta.*(1-gate.^2).*expansion_gain.*sigma_dot/(2*sigma_star);
    upper = rho+expansion;
    lower = -rho-expansion;
    % Same log format as controller_my; scalar switch xi is not applicable (NaN).
    % Here e is the tracking error; eta is the available expansion range.
    global eta_p_history
    if isempty(eta_p_history) || t < eta_p_history(end, 1)
        eta_p_history = zeros(0, 6);
    end
    eta_p_history(end + 1, :) = [t, e(:)', upper(:)', NaN];
    upper_dot = rho_dot+expansion_dot;
    lower_dot = -rho_dot-expansion_dot;
    s_actual = (e-lower)./(upper-lower);
    % Numerical safeguard only: do NOT disguise a true envelope violation.
    s = min(max(s_actual,1e-4),1-1e-4);
    chi = log(s)-log1p(-s);
    Lambda = 1./(s.*(1-s).*(upper-lower));
    % o/Lambda in (48), evaluated at the same safeguarded error as chi.
    o_over_Lambda = -(1-s).*lower_dot-s.*upper_dot;
    u_xy = -k1.*chi./Lambda+ref_dot-o_over_Lambda ...
           -3./(2*a1).*Lambda.*chi;

    % Match controller_my's Cartesian pre-clipping (both entries are m/s).
    % These are chosen Cartesian limits, not the physical v/w limits.
    u_xy_requested = u_xy;
    lo_xy = [0; -2.84];
    hi_xy = [0.15; 2.84];
    b = [cos(theta), -l*sin(theta); sin(theta), l*cos(theta)];
    u_raw = b\u_xy;
    u = min(max(u_raw,lo_xy),hi_xy);
    % Total Cartesian loss includes pre-clipping AND actuator saturation.
    delta_xy = (u_xy-u_xy_requested) + b*(u-u_raw);
    state.mismatch = abs(delta_xy);
    state.last_t = t;
    v = u(1); w = u(2);
    info.error = e;
    info.base_bound = rho;
    info.lower_bound = lower;
    info.upper_bound = upper;
    info.eta = eta;
    info.expansion = expansion;
    info.expansion_dot = expansion_dot;
    info.sigma = state.sigma;
    info.chi = chi;
    info.saturation_error_xy = delta_xy;
    info.u_xy_requested = u_xy_requested;
    info.u_xy = u_xy;
    info.u_raw = u_raw;
    info.xy_saturated = any(u_xy ~= u_xy_requested);
    info.actuator_saturated = any(u ~= u_raw);
    info.saturated = info.xy_saturated || info.actuator_saturated;
    info.envelope_violation = s_actual <= 0 | s_actual >= 1;
    info.output_violation = q <= output_limits(:,1) | q >= output_limits(:,2);
end

function [v, w, state, info] = controller_swcontrol2(x_current, x_desired, X_i2_hat, t, l, v_cmd, state)
    % Karayiannidis, Droukas & Doulgeri, ECC 2016, Eqs. (3), (13), (14), (31).
    % KINEMATIC adaptation of the paper's scalar integrator / reference velocity:
    % u_fb=-(alpha+ks).*e-k.*h(e./rho), alpha=-rho_dot./rho.
    % h(x)=pi/4*sin(pi*x) for |x|<1 and zero otherwise, coordinatewise.
    % This is continuous region-dependent feedback, NOT a switching protocol.
    % The manipulator torque/passivity controller (32) is not implemented.
    % Observer cancellation, look-ahead mapping and actuator clipping below
    % are vehicle adaptations; the paper's guarantees do not cover clipping.
    % Pass [] initially and retain state separately for each vehicle.
    validateattributes(l,{'numeric'},{'scalar','real','finite','positive'});
    validateattributes(t,{'numeric'},{'scalar','real','finite','nonnegative'});
    validateattributes(x_current,{'numeric'},{'vector','numel',3,'real','finite'});
    validateattributes(x_desired,{'numeric'},{'vector','numel',2,'real','finite'});
    validateattributes(X_i2_hat,{'numeric'},{'vector','numel',2,'real','finite'});
    validateattributes(v_cmd,{'numeric'},{'vector','numel',2,'real','finite'});
    theta=x_current(3);
    e=reshape(x_current(1:2),2,1)+l*[cos(theta);sin(theta)]-x_desired(:);
    % Vehicle-scale envelope matches controller_my, not the arm simulation.
    rho_initial=[0.10;0.10]; rho_inf=[0.02;0.02]; decay_rate=[1;1];
    ks=[5;5]; k=[0.4;0.4]; % Paper Section IV reference-velocity gains.
    if nargin<7 || isempty(state)
        state.t0=t;
        state.rho0=max(rho_initial,abs(e)+0.02);
    end
    assert(t>=state.t0,'control:swcontrol2Time', ...
        'Reset controller_swcontrol2 state with [] before restarting time.');
    transient=(state.rho0-rho_inf).*exp(-decay_rate*(t-state.t0));
    rho=transient+rho_inf;
    rho_dot=-decay_rate.*transient;
    alpha=-rho_dot./rho;
    normalized_error=e./rho;
    nominal=abs(normalized_error)<1;
    h=zeros(2,1);
    h(nominal)=(pi/4)*sin(pi*normalized_error(nominal));
    proportional=-(alpha+ks).*e;
    potential=-k.*h;
    cartesian_velocity=v_cmd(:)-X_i2_hat(:)+proportional+potential;
    inv_b=[cos(theta),sin(theta);-sin(theta)/l,cos(theta)/l];
    raw=inv_b*cartesian_velocity;
    lo=[0;-2.5]; hi=[0.15;2.5]; % Same actuator bounds as controller_my.
    u=min(max(raw,lo),hi);
    v=u(1); w=u(2);
    state.contact_reaction=~nominal;
    % Last column is a REGION indicator, not an explicit switching state.
    global eta_p_history
    if isempty(eta_p_history) || t<eta_p_history(end,1)
        eta_p_history=zeros(0,6);
    end
    eta_p_history(end+1,:)=[t,e',rho',double(any(~nominal))];
    info.error=e; info.rho=rho; info.phi=rho; info.rho_dot=rho_dot;
    info.alpha=alpha; info.normalized_error=normalized_error;
    info.h=h; info.proportional_feedback=proportional;
    info.potential_feedback=potential; info.ks=ks; info.k=k;
    info.contact_reaction=~nominal;
    info.region_index=double(any(~nominal));
    info.has_discrete_switch=false;
    info.cartesian_velocity=cartesian_velocity;
    info.u_raw=raw; info.saturated=any(raw<lo | raw>hi);
end

function [v, w, state, info] = controller_swcontrol(x_current, x_desired, X_i2_hat, t, l, v_cmd, state)
    % Bikas & Rovithakis, Automatica 165 (2024), 111663, Eqs. (5)-(10).
    % Robot adaptation: each look-ahead coordinate is a first-order channel
    % (n=1, g=1) before actuator saturation. T(xi)=log((1+xi)/(1-xi)).
    % The two channels share a switch because saturation of [v;w] couples
    % them. The paper's scalar, symmetric-saturation theorem does not apply
    % directly to this robot with v >= 0. Gains below are robot-scale choices.
    % Feedforward and observer compensation are additions to the paper.
    % Pass [] at initialization, then retain returned state PER VEHICLE.
    % info exposes the envelope, mode and saturation for comparison plots.
    validateattributes(l, {'numeric'}, {'scalar','real','finite','positive'});
    validateattributes(t, {'numeric'}, {'scalar','real','finite','nonnegative'});
    validateattributes(x_current, {'numeric'}, {'vector','numel',3,'real','finite'});
    validateattributes(x_desired, {'numeric'}, {'vector','numel',2,'real','finite'});
    validateattributes(X_i2_hat, {'numeric'}, {'vector','numel',2,'real','finite'});
    validateattributes(v_cmd, {'numeric'}, {'vector','numel',2,'real','finite'});
    theta = x_current(3);
    q = x_current(1:2);
    e = q(:) + l*[cos(theta); sin(theta)] - x_desired(:);

    xi_lo = 0.95;
    xi_up = 0.95;
    phi_inf = [0.02; 0.02];
    lambda = [0.5; 0.5];
    k_phi = [0.08; 0.08];
    k_sigma = [0.05; 0.05];
    p = 5; % Eq. (8b): p^i = p for each n=1 channel.
    if nargin < 7 || isempty(state)
        state.safety = false;
        state.phi0 = max([0.10; 0.10], abs(e)/xi_lo + 0.02);
        state.t0 = t;
    end
    assert(t >= state.t0, 'control:swcontrolTime', ...
        'Reset the switching state with [] before restarting time.');
    phi = (state.phi0 - phi_inf).*exp(-lambda*(t-state.t0)) + phi_inf;
    % Same log format as controller_my; scalar switch xi is not applicable (NaN).
    global eta_p_history
    if isempty(eta_p_history) || t < eta_p_history(end, 1)
        eta_p_history = zeros(0, 6);
    end
    eta_p_history(end + 1, :) = [t, e(:)', phi(:)', NaN];
    xi = e./phi;
    inv_b = [cos(theta), sin(theta); -sin(theta)/l, cos(theta)/l];
    offset = v_cmd(:) - X_i2_hat(:);
    lo = [0; -2.84];
    hi = [0.15; 2.84];

    % Evaluate PPC when active or when Safety can return to PPC.
    u_phi_vw = [NaN; NaN];
    ppc_saturated = false;
    if ~state.safety || all(abs(xi) <= xi_lo)
        u_phi = -k_phi.*(log1p(xi) - log1p(-xi));
        u_phi_vw = inv_b*(offset + u_phi);
        ppc_saturated = any(u_phi_vw <= lo | u_phi_vw >= hi);
    end
    if state.safety
        if all(abs(xi) <= xi_lo)
            state.safety = false;
        end
    elseif (ppc_saturated && any(abs(xi) >= xi_up))
        state.safety = true;
    end

    if state.safety
        u_sigma = -k_sigma.*xi.^p;
        u_raw = inv_b*(offset + u_sigma);
    else
        u_raw = u_phi_vw;
    end
    % Record the actual mode after the hysteresis update, per controller call.
    eta_p_history(end, 6) = double(state.safety);
    u = min(max(u_raw, lo), hi);
    v = u(1);
    w = u(2);
    info.error = e;
    info.phi = phi;
    info.xi = xi;
    info.safety = state.safety;
    info.ppc_saturated = ppc_saturated;
    info.u_raw = u_raw;
    info.saturated = any(u_raw < lo | u_raw > hi);
end
    end
end
