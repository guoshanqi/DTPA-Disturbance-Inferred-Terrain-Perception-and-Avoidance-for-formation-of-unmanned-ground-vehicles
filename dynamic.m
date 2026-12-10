function dx = dynamic(~,x,v,w,eta_v,eta_w,miu)
    dx1 = cos(x(3))*v - cos(x(3))*eta_v + sin(x(3))*miu;
    dy = sin(x(3))*v - sin(x(3))*eta_v + cos(x(3))*miu;
    dtheta = w - eta_w;
    dx = [dx1;dy;dtheta];
end
