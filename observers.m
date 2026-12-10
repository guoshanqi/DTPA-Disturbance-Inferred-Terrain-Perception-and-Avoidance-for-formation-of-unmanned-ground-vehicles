classdef observers
    methods(Static)

function [X_i1_hat, X_i2_hat] = D_observer(b,U, e_i1, e_i2, X_i1_hat_last, X_i2_hat_last, time_now, time_next, flag, flag_time)
        pt = 0.3;
        dt = time_now - flag_time;
        if flag == 1 && time_now < flag_time + pt
            miu = exp(dt);
            xi = 0;
        else
            miu = exp(pt);
            xi = 1;
        end
        alpha_1 = 0.9*1;
        alpha_2 = 0.9*2-1;
        beta_1 = 100/90*1;
        beta_2 = 100/90*2-1;
        s1 = 10;
        s2 = 50;
        k1 = 0.001;
        k2 = -0.001;
    [~,X] = ode45(@(t,x) Do_diff_X(t, x, e_i1, e_i2, U, b), [time_now, time_next], [X_i1_hat_last; X_i2_hat_last]);
    X_i1_hat = X(end,1:2)';
    X_i2_hat = X(end,3:4)';

    function dx = Do_diff_X(~, x, e_i1, e_i2, U, b)
        dx = zeros(4,1);

        x2 = x(3:4);

        dx(1:2) = x2 + b*U + s1 * (xi*sign(e_i1).*abs(e_i1).^alpha_1 + (1-xi)*miu*sign(e_i1).*abs(e_i1).^beta_1) + xi*k1 * sign(e_i1);
        dx(3:4) =            s2 * (xi*sign(e_i1).*abs(e_i1).^alpha_2 + (1-xi)*miu*sign(e_i1).*abs(e_i1).^beta_2) + xi*k2 * sign(e_i2);
    end

end

function [X_i1_hat, X_i2_hat] = D_PT_observer(b, U, e_i1, X_i1_hat_last, X_i2_hat_last, time_now, time_next, flag, flag_time)
    paper = 1;
    pt = 0.3;
    dt = time_now - flag_time;
    if paper == true
        if flag == 1 && time_now < flag_time + pt
            miu = pt/(pt - dt);
            xi = 0;
        else
            miu = 0;
            xi = 1;
        end
        phi_e1 = e_i1 + 0.05 * abs(e_i1).^0.8.*sign(e_i1) + 0.05 * abs(e_i1).^1.5.*sign(e_i1);

        l2 = 3;
        beta2 = 250;
        l1 = 4.2;
        beta1 = 20;

        [~,X] = ode45(@(t,x) Do_diff_X(t, x, phi_e1, U, miu, xi, beta1, beta2, b), [time_now, time_next], [X_i1_hat_last; X_i2_hat_last]);
    else

        if flag == 1 && time_now < flag_time + pt
            miu = pt/(pt - dt);
            phi = 1;
        else
            miu = 1;
            phi = 0;
        end
        xi1 = 5;
        xi2 = 2;
        ita1 = 5;
        ita2 = 0.1;
        k2 = 0.1;
        k1 = 1*k2^0.3;
        l1 = 1;
        l2 = 0.9;

        [~,X] = ode45(@(t,x) Do1_diff_X(t, x, e_i1, U, miu, b), [time_now, time_next], [X_i1_hat_last; X_i2_hat_last]);
    end
    X_i1_hat = X(end,1:2)';
    X_i2_hat = X(end,3:4)';

    function dx = Do_diff_X(~, x, e_i1, U, miu, xi, beta1, beta2, b)
        dx = zeros(4,1);

        x2 = x(3:4);

        dx(1:2) = x2 + b*U + miu * l1 * e_i1 + xi * beta1 * e_i1;
        dx(3:4) =            miu^2 * l2 * e_i1 + xi * beta2 * e_i1;
    end

    function dx = Do1_diff_X(~, x, e_i1, U, miu, b)
        dx = zeros(4,1);

        x2 = x(3:4);

        dx(1:2) = x2 + b*U + miu * l1 * xi1 * e_i1           + (1-phi) * k1 * ita1 * abs(e_i1).^0.5 .* sign(e_i1);
        dx(3:4) =          phi * l2 * xi2^2 * miu^2 * e_i1 + (1-phi) * k2 * ita2 * abs(e_i1).^0 .* sign(e_i1);
    end

end

function [X_i1_hat, X_i2_hat] = D_my_observer(b, U, e_i1, X_i1_hat_last, X_i2_hat_last, time_now, time_next, flag_time)
    pt = 0.3;
    dt = time_now - flag_time;
    beta = 20*exp(-10*(dt-pt).^2);
    % miu = 40;
    miu = 5-4*exp(-2*(dt)) ;

    [~,X] = ode45(@(t,x) my_diff_X(t, x, e_i1, U, miu, b), [time_now, time_next], [X_i1_hat_last; X_i2_hat_last]);
    X_i1_hat = X(end,1:2)';
    X_i2_hat = X(end,3:4)';

    function dx = my_diff_X(~, x, e_i1, U, miu, b)
        dx = zeros(4,1);

        x2 = x(3:4);

        % dx(1:2) = x2 + b*U + 4/3 * (miu + beta) * e_i1;
        % dx(3:4) = 5/3 * (miu+beta)^2 * e_i1;
        dx(1:2) = x2 + b*U + 4/3 * (miu + beta) * e_i1;
        dx(3:4) = 5/3 * (miu+beta)^2 * e_i1;
    end
end

function [X_i1_hat, X_i2_hat] = D_ID_observer(b, U, e_i1, X_i1_hat_last, X_i2_hat_last, time_now, time_next, flag_time)

    miu = 60-59*exp(-2*(time_now-flag_time));

    [~,X] = ode45(@(t,x) my_diff_X(t, x, e_i1, U, miu,b), [time_now, time_next], [X_i1_hat_last; X_i2_hat_last]);
    X_i1_hat = X(end,1:2)';
    X_i2_hat = X(end,3:4)';

    function dx = my_diff_X(~, x, e_i1, U, miu,b)
        dx = zeros(4,1);

        x2 = x(3:4);

        dx(1:2) = x2 + b*U + 4/3 * miu * e_i1;
        dx(3:4) = 5/3 * miu^2 * e_i1;
    end
end

function [X_i1_hat, X_i2_hat] = D_Linear_observer(b, U, e_i1, X_i1_hat_last, X_i2_hat_last, time_now, time_next, ~)

    miu = 40;

    [~,X] = ode45(@(t,x) my_diff_X(t, x, e_i1, U, miu,b), [time_now, time_next], [X_i1_hat_last; X_i2_hat_last]);
    X_i1_hat = X(end,1:2)';
    X_i2_hat = X(end,3:4)';

    function dx = my_diff_X(~, x, e_i1, U, miu,b)
        dx = zeros(4,1);

        x2 = x(3:4);

        dx(1:2) = x2 + b*U + 4/3 * miu * e_i1;
        dx(3:4) = 5/3 * miu^2 * e_i1;
    end
end

function [X_i1_hat, X_i2_hat] = D_Linear_observer2(b, U, e_i1, X_i1_hat_last, X_i2_hat_last, time_now, time_next, flag_time)

    miu = 60-59*exp(-2*(time_now-flag_time));

    [~,X] = ode45(@(t,x) my_diff_X(t, x, e_i1, U, miu,b), [time_now, time_next], [X_i1_hat_last; X_i2_hat_last]);
    X_i1_hat = X(end,1:2)';
    X_i2_hat = X(end,3:4)';

    function dx = my_diff_X(~, x, e_i1, U, miu,b)
        dx = zeros(4,1);

        x2 = x(3:4);

        dx(1:2) = x2 + b*U + 4/3 * miu * e_i1;
        dx(3:4) = 5/3 * miu^2 * e_i1;
    end
end

    end
end
