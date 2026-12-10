function [v_cmd, benchmark_state, qp_info] = leader_control_ref( ...
        leader_pos, p_ref, obs_pos, obs_d, obs_ids, gamma, lambda, ...
        v_nom, manual_mode, current_time, obs_heading, offset_length, obs_vw, v_ref)
%LEADER_CONTROL_REF Current-sample benchmark with moving-follower CBFs.
% v_ref is the current 2-D reference velocity; omitted means a stationary target.
% obs_pos is the current OFFSET POINT position (consistent with B(theta)).
% rho=norm(d_hat); rho_dot uses the configured fixed value (no filtering).
% x_i_dot=B(theta)*[v_i;omega_i]+d_hat using the currently held actuator input.
% h0=norm(x_l-x_i)^2-l^2 is hard; h1=h0-k*rho is soft via shared delta.
% Hard RHS: 2*q'*x_i_dot-gamma_0*h0.
% Soft RHS: 2*q'*x_i_dot+k*rho_dot-gamma_1*h1.
% obs_vw is 2-by-N, in the same order as positions/headings/IDs.
% Only current disturbed samples are used; no disturbance memory is retained.
% Goal tracking, command-change penalty and heading-based actuator bounds
% use the same formulation as leader_control.
% CLF: e'*u <= lambda*(e'*u_nom)+s_clf, with independent s_clf>=0.

    validateattributes(leader_pos,{'numeric'},{'real','finite','numel',2});
    validateattributes(p_ref,{'numeric'},{'real','finite','numel',2});
    validateattributes(current_time,{'numeric'},{'real','finite','scalar'});
    validateattributes(gamma,{'numeric'},{'real','finite','scalar','positive'});
    validateattributes(lambda,{'numeric'},{'real','finite','scalar','nonnegative'});
    validateattributes(v_nom,{'numeric'},{'real','finite','scalar','nonnegative'});
    validateattributes(manual_mode,{'logical','numeric'},{'scalar','binary'});
    leader_pos=leader_pos(:); p_ref=p_ref(:);
    if nargin<14 || isempty(v_ref), v_ref=zeros(2,1); end
    validateattributes(v_ref,{'numeric'},{'real','finite','numel',2});
    v_ref=v_ref(:);
    % --------------------------- USER SETTINGS ---------------------------
    BARRIER_K=5;
    SAFETY_DISTANCE=0.2;
    BENCHMARK_DISTURBANCE_THRESHOLD=0.03;
    RHO_DOT_FIXED=0.1; % Prescribed disturbance-magnitude derivative in the soft CBF.
    gamma_0=gamma;
    gamma_1=gamma;
    SOFT_CBF_WEIGHT=10;
    CLF_WEIGHT=10; % Penalty for relaxing the CLF; independent of CBF slack.
    VELOCITY_CHANGE_WEIGHT=0.5; % eta; stronger smoothing, with slower response
    % ---------------------------------------------------------------------
    if nargin<11
        if ~isempty(obs_ids)
            error('leader_control_ref:FollowerHeadings','Supply current follower headings as argument 11.');
        end
        obs_heading=zeros(1,0);
    end
    if nargin<12 || isempty(offset_length), offset_length=0.01; end
    [~,obs_pos,obs_d]=validate_follower_observations(obs_ids,obs_pos,obs_d);
    validateattributes(obs_heading,{'numeric'},{'real','finite','numel',numel(obs_ids)});
    validateattributes(offset_length,{'numeric'},{'real','finite','scalar','positive'});
    if nargin<13
        if ~isempty(obs_ids)
            error('leader_control_ref:BenchmarkDynamics', ...
                'Supply obs_vw for the dynamic benchmark.');
        end
        obs_vw=zeros(2,0);
    end
    validateattributes(obs_vw,{'numeric'},{'real','finite','size',[2,numel(obs_ids)]});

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
    magnitudes=vecnorm(obs_d,2,1);
    valid=all(isfinite(obs_pos),1) & all(isfinite(obs_d),1) & ...
        magnitudes>0 & magnitudes>=BENCHMARK_DISTURBANCE_THRESHOLD;
    columns=find(valid);
    item_template=struct('follower_id',0,'center',zeros(2,1),'g',0, ...
        'position',zeros(2,1),'rho',0,'a',0,'center_dot',zeros(2,1), ...
        'g_dot',0,'alpha',0,'observed',true);
    benchmark_state=repmat(item_template,1,numel(columns));
    for j=1:numel(columns)
        column=columns(j); theta_i=obs_heading(column);
        B_i=[cos(theta_i),-offset_length*sin(theta_i);sin(theta_i),offset_length*cos(theta_i)];
        benchmark_state(j).follower_id=obs_ids(column);
        benchmark_state(j).center=obs_pos(:,column);
        benchmark_state(j).position=obs_pos(:,column);
        benchmark_state(j).g=magnitudes(column); benchmark_state(j).rho=magnitudes(column);
        benchmark_state(j).center_dot=B_i*obs_vw(:,column)+obs_d(:,column);
        benchmark_state(j).g_dot=RHO_DOT_FIXED;
    end
    m=numel(benchmark_state); cbf_indices=1:m; cbf_state=benchmark_state; n_cbf=m;
    e=leader_pos-p_ref;
    % Match leader_control: constant nominal speed toward the target.
    if norm(e)>0
        u_nom=-v_nom*e/norm(e);
    else
        u_nom=zeros(2,1); % Avoid division by zero at the target.
    end
    A_hard=zeros(n_cbf,3); b_hard=zeros(n_cbf,1);
    A_soft=zeros(n_cbf,3); b_soft=zeros(n_cbf,1);
    terms=zeros(3,n_cbf); h0=zeros(1,n_cbf); h1=zeros(1,n_cbf);
    radii=zeros(1,n_cbf);
    center_terms=zeros(1,n_cbf); radius_terms=zeros(1,n_cbf);
    for j=1:n_cbf
        item=cbf_state(j);
        q=leader_pos-item.center;
        g=item.g;
        radii(j)=sqrt(BARRIER_K*g+SAFETY_DISTANCE^2);
        h0(j)=q'*q-SAFETY_DISTANCE^2;
        h1(j)=h0(j)-BARRIER_K*g;
        terms(:,j)=[-gamma_1*h1(j);2*q'*item.center_dot;BARRIER_K*item.g_dot];
        center_terms(j)=2*q'*item.center_dot;
        radius_terms(j)=BARRIER_K*item.g_dot;
        A_hard(j,:)=[-2*q',0];
        b_hard(j)=gamma_0*h0(j)-center_terms(j);
        A_soft(j,:)=[-2*q',-1];
        b_soft(j)=gamma_1*h1(j)-center_terms(j)-radius_terms(j);
    end
    if manual_mode
        raw_velocity=v_ref-e;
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
    %% 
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
    qp_info.reference_position=p_ref; qp_info.reference_velocity=v_ref;
    qp_info.u_min=input_constraints.component_min;
    qp_info.u_max=input_constraints.component_max;
    qp_info.input_constraints=input_constraints;
    qp_info.reference_vw=input_constraints.inverse_B*v_cmd;
    qp_info.input_A=input_constraints.A; qp_info.input_b=input_constraints.b;
    qp_info.max_input_violation=max([0;input_constraints.A*v_cmd-input_constraints.b]);
    qp_info.soft_cbf_weight=SOFT_CBF_WEIGHT;
    qp_info.clf_weight=CLF_WEIGHT; qp_info.clf_lambda=lambda;
    qp_info.clf_value=0.5*(e'*e); qp_info.clf_derivative=e'*(v_cmd-v_ref);
    qp_info.gamma_0=gamma_0; qp_info.gamma_1=gamma_1;
    qp_info.memory_count=m;
    qp_info.cbf_memory_indices=cbf_indices;
    qp_info.cbf_follower_ids=[cbf_state.follower_id];
    qp_info.follower_ids=[benchmark_state.follower_id];
    qp_info.centers=reshape([benchmark_state.center],2,m);
    qp_info.g=[benchmark_state.g]; qp_info.g_dot=[benchmark_state.g_dot];
    qp_info.center_dot=reshape([benchmark_state.center_dot],2,m);
    qp_info.memory_a=[benchmark_state.a]; qp_info.memory_rho=[benchmark_state.rho];
    qp_info.memory_alpha=[benchmark_state.alpha];
    qp_info.memory_positions=reshape([benchmark_state.position],2,m);
    qp_info.barrier_k=BARRIER_K; qp_info.safety_distance=SAFETY_DISTANCE;
    qp_info.benchmark_enabled=true;
    qp_info.benchmark_threshold=BENCHMARK_DISTURBANCE_THRESHOLD;
    qp_info.cbf_g_threshold=BENCHMARK_DISTURBANCE_THRESHOLD;
    
end

function [velocity,info]=solve_leader_qp(u_nom,w,u_previous,eta,A_hard,b_hard,A_soft,b_soft,A_input,b_input,e,lambda,w_clf)
    info=empty_qp_info();
    % Decision vector z=[u_x;u_y;delta_cbf;s_clf].
    H=diag([1+eta,1+eta,w,w_clf]); f=[-u_nom-eta*u_previous;0;0];
    A_clf=[e',0,-1]; b_clf=lambda*(e'*u_nom);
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
        velocity=zeros(2,1);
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
        'max_cbf_violation',0,'cbf_terms',zeros(3,0),'cbf_lower_bound',[], ...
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
