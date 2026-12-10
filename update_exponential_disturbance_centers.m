function state=update_exponential_disturbance_centers( ...
        obs_ids,obs_pos,obs_d,current_time,settings)
%UPDATE_EXPONENTIAL_DISTURBANCE_CENTERS One memory per stable follower ID.
% g starts at zero. At the first g>cbf_g_threshold with a valid current
% position, initialize c=x_i once, then retain/update this center thereafter.
% No events, spatial matching or lifecycle timers.
% c_dot=a(rho)*(x_i-c), g_dot=a(rho)*(rho-g),
% a=a_max*atan((2*rho/d_max)^p) (current user-selected rate).
% Propagate the previous held input exactly, then accept the current sample.
    [obs_ids,obs_pos,obs_d]=validate_follower_observations(obs_ids,obs_pos,obs_d);
    validateattributes(current_time,{'numeric'},{'real','finite','scalar'});
    validateattributes(settings.a_max,{'numeric'},{'real','finite','scalar','nonnegative'});
    validateattributes(settings.d_max,{'numeric'},{'real','finite','scalar','positive'});
    validateattributes(settings.p,{'numeric'},{'real','finite','scalar','positive'});
    if ~isfield(settings,'cbf_g_threshold'), settings.cbf_g_threshold=0.005; end
    validateattributes(settings.cbf_g_threshold,{'numeric'},{'real','finite','scalar','nonnegative'});
    persistent memory previous_time
    template=struct('follower_id',0,'center',zeros(2,1),'g',0, ...
        'position',zeros(2,1),'rho',0,'a',0,'center_dot',zeros(2,1), ...
        'g_dot',0,'alpha',0,'observed',false,'center_initialized',false);
    if isempty(previous_time) || current_time<previous_time
        memory=repmat(template,1,0); previous_time=current_time;
    end
    dt=current_time-previous_time;
    for j=1:numel(memory)
        item=memory(j);
        item.alpha=-expm1(-item.a*dt);
        item.center=item.center+item.alpha*(item.position-item.center);
        item.g=item.g+item.alpha*(item.rho-item.g);
        item.rho=0; item.position=item.center; item.observed=false;
        memory(j)=item;
    end
    magnitudes=vecnorm(obs_d,2,1);
    valid=all(isfinite(obs_pos),1) & all(isfinite(obs_d),1) & isfinite(magnitudes);
    for column=find(valid)
        id=obs_ids(column);
        j=find([memory.follower_id]==id,1);
        if isempty(j)
            j=numel(memory)+1; memory(j)=template;
            memory(j).follower_id=id; % template initializes center and g to zero
        end
        memory(j).position=obs_pos(:,column);
        memory(j).rho=magnitudes(column); memory(j).observed=true;
    end
    for j=1:numel(memory)
        if ~memory(j).center_initialized && memory(j).observed && ...
                memory(j).g>settings.cbf_g_threshold
            memory(j).center=memory(j).position;
            memory(j).center_initialized=true;
        end
        memory(j).a=settings.a_max*atan((2*memory(j).rho/settings.d_max)^settings.p);
        memory(j).center_dot=memory(j).a*(memory(j).position-memory(j).center);
        memory(j).g_dot=memory(j).a*(memory(j).rho-memory(j).g);
    end
    previous_time=current_time;
    state=memory;
end
