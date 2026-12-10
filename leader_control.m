function [v_cmd, memory_state, qp_info] = leader_control( ...
        leader_pos, p_ref, obs_pos, obs_d, obs_ids, gamma, lambda, ...
        v_nom, manual_mode, current_time, obs_heading, offset_length)
%LEADER_CONTROL Hard basic safety and soft extra avoidance in a bounded QP.
% All followers are supplied from t=0, including zero-disturbance followers.
% Followers contribute CBFs above the remembered-magnitude threshold below.
% Zero/missing current disturbance does not deactivate a positive memory.
% p_ref is a fixed target point; nominal velocity points toward this target.
% obs_pos/obs_d: 2-by-N. obs_ids: unique positive follower IDs, one per column.
% c_dot=a(rho)*(x_i-c), g_dot=a(rho)*(rho-g),
% a=a_max*atan((2*rho/d_max)^p) (current user-selected rate).
% Initialize c to the current follower position on its first CBF activation.
% No events, lifecycle timers or spatial matching.
% h0=norm(x_l-c)^2-l^2, h1=h0-k*g.
% Hard: 2*q'*u >= 2*q'*c_dot-gamma_0*h0.
% Soft: 2*q'*u+delta >= 2*q'*c_dot+k*g_dot-gamma_1*h1.
% Minimize 0.5*norm(u-u_nom)^2+0.5*w*delta^2
%          +0.5*eta*norm(u-u_previous)^2+0.5*w_clf*s_clf^2.
% CLF: V=0.5*norm(x_l-p_ref)^2, e'*u <= lambda*(e'*u_nom)+s_clf.
% lambda scales the requested nominal progress (lambda=1 matches u_nom).
% delta>=0 and s_clf>=0 are independent CBF and CLF relaxation variables.
% Select a currently undisturbed follower and constrain B(theta)\u to
% 0<=v<=0.15, |omega|<=2.5, using its current heading and offset length.
% obs_heading supplies radians in the same column/ID order as obs_pos.
% A single delta relaxes all extra-avoidance rows. No post-QP clamp.
% Soft CLF is active on every QP step, including when no CBF is active.
% Manual mode retains its original norm clamp and bypasses the QP.

    validateattributes(leader_pos,{'numeric'},{'real','finite','numel',2});
    validateattributes(p_ref,{'numeric'},{'real','finite','numel',2});
    validateattributes(current_time,{'numeric'},{'real','finite','scalar'});
    validateattributes(gamma,{'numeric'},{'real','finite','scalar','positive'});
    validateattributes(lambda,{'numeric'},{'real','finite','scalar','nonnegative'});
    validateattributes(v_nom,{'numeric'},{'real','finite','scalar','nonnegative'});
    validateattributes(manual_mode,{'logical','numeric'},{'scalar','binary'});
    leader_pos=leader_pos(:); p_ref=p_ref(:);
    % --------------------------- USER SETTINGS ---------------------------
    memory_settings.a_max=1; % 1/s
    memory_settings.d_max=0.15;
    memory_settings.p=1;
    memory_settings.cbf_g_threshold=0.005;
    BARRIER_K=4.5;
    SAFETY_DISTANCE=0.5;
    gamma_0=gamma;
    gamma_1=gamma;
    SOFT_CBF_WEIGHT=10;
    CLF_WEIGHT=0.1; % Penalty for relaxing goal convergence; independent of CBF slack.
    VELOCITY_CHANGE_WEIGHT=0; % eta; stronger smoothing, with slower response
    % ---------------------------------------------------------------------
    if nargin<11
        if ~isempty(obs_ids)
            error('leader_control:FollowerHeadings','Supply current follower headings as argument 11.');
        end
        obs_heading=zeros(1,0);
    end
    if nargin<12 || isempty(offset_length), offset_length=0.01; end
    [~,obs_pos,obs_d]=validate_follower_observations(obs_ids,obs_pos,obs_d);
    validateattributes(obs_heading,{'numeric'},{'real','finite','numel',numel(obs_ids)});
    validateattributes(offset_length,{'numeric'},{'real','finite','scalar','positive'});
    persistent previous_index previous_heading previous_time previous_velocity
    if isempty(previous_time) || current_time<previous_time
        previous_index=1; previous_heading=0;
        previous_velocity=zeros(2,1);
    end
    rho_now=vecnorm(obs_d,2,1);
    index=find(rho_now==0,1); % First zero-disturbance column, in input order.
    if isempty(index) && ~isempty(obs_ids)
        index=min(previous_index,numel(obs_ids));
    end
    if ~isempty(index)
        theta=obs_heading(index); reference_id=obs_ids(index); reference_rho=rho_now(index);
        previous_index=index; previous_heading=theta;
    else
        theta=previous_heading; reference_id=nan; reference_rho=nan;
    end
    previous_time=current_time;
    inverse_B=[cos(theta),sin(theta);-sin(theta)/offset_length,cos(theta)/offset_length];
    B=[cos(theta),-offset_length*sin(theta);sin(theta),offset_length*cos(theta)];
    actuator_min=[0;-2.5]; actuator_max=[0.15;2.5];
    input_constraints=struct('index',index,'follower_id',reference_id,'heading',theta, ...
        'rho',reference_rho,'is_undisturbed',reference_rho==0, ...
        'heading_is_current',~isempty(index),'inverse_B',inverse_B, ...
        'A',[inverse_B;-inverse_B],'b',[actuator_max;-actuator_min], ...
        'actuator_min',actuator_min,'actuator_max',actuator_max, ...
        'component_min',sum(min(B.*actuator_min.',B.*actuator_max.'),2), ...
        'component_max',sum(max(B.*actuator_min.',B.*actuator_max.'),2));
    A_input=[input_constraints.A,zeros(4,1)]; b_input=input_constraints.b;
    memory_state=update_exponential_disturbance_centers( ...
        obs_ids,obs_pos,obs_d,current_time,memory_settings);
    m=numel(memory_state);
    cbf_mask=[memory_state.g]>memory_settings.cbf_g_threshold;
    cbf_mask=cbf_mask & [memory_state.center_initialized];
    cbf_indices=find(cbf_mask);
    cbf_state=memory_state(cbf_indices);
    n_cbf=numel(cbf_state);
    e=leader_pos-p_ref;
    u_nom=-v_nom*e/norm(e);
    A_hard=zeros(n_cbf,3); b_hard=zeros(n_cbf,1);
    A_soft=zeros(n_cbf,3); b_soft=zeros(n_cbf,1);
    terms=zeros(5,n_cbf); h0=zeros(1,n_cbf); h1=zeros(1,n_cbf);
    radii=zeros(1,n_cbf);
    center_terms=zeros(1,n_cbf); radius_terms=zeros(1,n_cbf);
    for j=1:n_cbf
        item=cbf_state(j);
        q=leader_pos-item.center;
        a=item.a; g=item.g; rho=item.rho;
        radii(j)=sqrt(BARRIER_K*g+SAFETY_DISTANCE^2);
        h0(j)=q'*q-SAFETY_DISTANCE^2;
        h1(j)=h0(j)-BARRIER_K*g;
        terms(:,j)=[(2*a-gamma_1)*(q'*q); ...
            2*a*q'*(item.position-leader_pos); BARRIER_K*a*rho; ...
            BARRIER_K*(gamma_1-a)*g; gamma_1*SAFETY_DISTANCE^2];
        center_terms(j)=2*q'*item.center_dot;
        radius_terms(j)=BARRIER_K*item.g_dot;
        A_hard(j,:)=[-2*q',0];
        b_hard(j)=gamma_0*h0(j)-center_terms(j);
        A_soft(j,:)=[-2*q',-1];
        b_soft(j)=gamma_1*h1(j)-center_terms(j)-radius_terms(j);
    end
    if manual_mode
        raw_velocity=-e;
        qp_info=empty_qp_info();
        v_cmd=clamp_vel(raw_velocity,v_nom);
    else
        [raw_velocity,qp_info]=solve_leader_qp( ...
            u_nom,SOFT_CBF_WEIGHT,previous_velocity,VELOCITY_CHANGE_WEIGHT, ...
            A_hard,b_hard,A_soft,b_soft,A_input,b_input,e,lambda,CLF_WEIGHT);
        v_cmd=raw_velocity;
        qp_info.cbf_terms=terms; qp_info.cbf_lower_bound=-b_soft.';
        qp_info.hard_cbf_lower_bound=-b_hard.';
        qp_info.h=h1; qp_info.h0=h0; qp_info.h1=h1; qp_info.radii=radii;
        qp_info.center_term=center_terms; qp_info.radius_term=radius_terms;
    end
    qp_info.previous_velocity=previous_velocity;
    qp_info.velocity_change=v_cmd-previous_velocity;
    qp_info.velocity_change_weight=VELOCITY_CHANGE_WEIGHT;
    previous_velocity=v_cmd; % Actual returned command, including manual/fallback output.
    qp_info.unclamped_velocity=raw_velocity;
    qp_info.unclamped_speed=norm(raw_velocity);
    qp_info.was_clamped=manual_mode && qp_info.unclamped_speed>v_nom;
    qp_info.qp_max_cbf_violation=qp_info.max_cbf_violation;
    qp_info.max_cbf_violation=max([0;qp_info.cbf_A*v_cmd-qp_info.cbf_b]);
    qp_info.speed=norm(v_cmd);
    qp_info.nominal_velocity=u_nom;
    qp_info.reference_position=p_ref; qp_info.reference_velocity=zeros(2,1);
    qp_info.u_min=input_constraints.component_min;
    qp_info.u_max=input_constraints.component_max;
    qp_info.input_constraints=input_constraints;
    qp_info.reference_vw=input_constraints.inverse_B*v_cmd;
    qp_info.input_A=input_constraints.A; qp_info.input_b=input_constraints.b;
    qp_info.max_input_violation=max([0;input_constraints.A*v_cmd-input_constraints.b]);
    qp_info.soft_cbf_weight=SOFT_CBF_WEIGHT;
    qp_info.clf_weight=CLF_WEIGHT; qp_info.clf_lambda=lambda;
    qp_info.clf_value=0.5*(e'*e); qp_info.clf_derivative=e'*v_cmd;
    qp_info.gamma_0=gamma_0; qp_info.gamma_1=gamma_1;
    qp_info.memory_count=m;
    qp_info.cbf_memory_indices=cbf_indices;
    qp_info.cbf_follower_ids=[cbf_state.follower_id];
    qp_info.follower_ids=[memory_state.follower_id];
    qp_info.centers=reshape([memory_state.center],2,m);
    qp_info.g=[memory_state.g]; qp_info.g_dot=[memory_state.g_dot];
    qp_info.center_dot=reshape([memory_state.center_dot],2,m);
    qp_info.memory_a=[memory_state.a]; qp_info.memory_rho=[memory_state.rho];
    qp_info.memory_alpha=[memory_state.alpha];
    qp_info.memory_positions=reshape([memory_state.position],2,m);
    qp_info.barrier_k=BARRIER_K; qp_info.safety_distance=SAFETY_DISTANCE;
    qp_info.cbf_g_threshold=memory_settings.cbf_g_threshold;
end

function [velocity,info]=solve_leader_qp(u_nom,w,u_previous,eta,A_hard,b_hard,A_soft,b_soft,A_input,b_input,e,lambda,w_clf)
    info=empty_qp_info();
    % Decision vector z=[u_x;u_y;delta_cbf;s_clf].
    H=diag([1+eta,1+eta,w,w_clf]); f=[-u_nom-eta*u_previous;0;0];
    A_clf=[e',0,-1]; b_clf = lambda*(e'*u_nom);
    A_other=[A_hard;A_soft;A_input];
    A=[A_other,zeros(size(A_other,1),1);A_clf];
    b=[b_hard;b_soft;b_input;b_clf];
    lower=[-inf;-inf;0;0]; upper=[inf;inf;inf;inf];
    options=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-9, ...
        'OptimalityTolerance',1e-10);
    [solution,~,exitflag]=quadprog(H,f,A,b,[],[],lower,upper,[],options);
    info.exitflag=exitflag;
    info.used_fallback=exitflag<=0 || isempty(solution) || any(~isfinite(solution));
    if ~info.used_fallback
        info.used_fallback=max([0;A*solution-b;lower-solution;solution-upper])>1e-7;
    end
    if info.used_fallback
        velocity=u_previous;
    else
        velocity=solution(1:2); info.soft_cbf_slack=solution(3);
        info.clf_slack=solution(4);
    end
    info.clf_A=A_clf; info.clf_b=b_clf;
    info.clf_deficit=max(0,e'*velocity-b_clf);
    if isfinite(info.clf_slack)
        info.max_clf_violation=max(0,e'*velocity-info.clf_slack-b_clf);
    end
    info.cbf_count=size(A_hard,1);
    info.hard_cbf_A=A_hard(:,1:2); info.hard_cbf_b=b_hard;
    info.soft_cbf_A=A_soft(:,1:2); info.soft_cbf_b=b_soft;
    % Existing caller diagnostics now report the hard basic-safety residual.
    info.cbf_A=info.hard_cbf_A; info.cbf_b=b_hard;
    info.max_cbf_violation=max([0;info.hard_cbf_A*velocity-b_hard]);
    info.max_hard_cbf_violation=info.max_cbf_violation;
    info.soft_cbf_deficit=max([0;info.soft_cbf_A*velocity-b_soft]);
    if isfinite(info.soft_cbf_slack)
        info.max_soft_cbf_violation=max([0;info.soft_cbf_A*velocity-info.soft_cbf_slack-b_soft]);
    end
    info.max_input_violation=max([0;A_input(:,1:2)*velocity-b_input]);
end

function info=empty_qp_info()
    info=struct('exitflag',nan,'used_fallback',false,'cbf_count',0, ...
        'cbf_A',zeros(0,2),'cbf_b',zeros(0,1),'clf_A',zeros(0,4), ...
        'clf_b',zeros(0,1),'clf_slack',nan,'clf_deficit',nan,'max_clf_violation',nan, ...
        'max_cbf_violation',0,'cbf_terms',zeros(5,0),'cbf_lower_bound',[], ...
        'h',[],'h0',[],'h1',[],'radii',[],'center_term',[],'radius_term',[], ...
        'hard_cbf_A',zeros(0,2),'hard_cbf_b',zeros(0,1), ...
        'soft_cbf_A',zeros(0,2),'soft_cbf_b',zeros(0,1), ...
        'soft_cbf_slack',nan,'soft_cbf_deficit',0,'max_hard_cbf_violation',0, ...
        'max_soft_cbf_violation',nan,'max_input_violation',0);
end

function velocity=clamp_vel(velocity,v_max)
    speed=norm(velocity);
    if speed>v_max, velocity=velocity*(v_max/speed); end
end
