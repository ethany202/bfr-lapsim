% Tire model (very!) simple
function [Fy, Fx] = tire(Fz, IA, alpha)
    muy = 1.2; 
    if IA > 0
        IA_loss = 0.8^rad2deg(IA);
    else
        IA_loss = 0.95^rad2deg(IA);
    end
    Fy = muy*Fz*IA_loss * rad2deg(alpha)/12;

    mux = 1.4;
    % lose long grip if using lateral grip
    mux_real = sqrt(mux^2 * (1- (rad2deg(alpha)/12^2) / muy^2));
    Fx_sat = 2000; % N
    Fx = min(mux_real * Fz * IA_loss, Fx_sat);
end