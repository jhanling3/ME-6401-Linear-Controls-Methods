function [u_min] = Min_Norm_Input_FeedForward(A,B,delta_x, T_end, t)
    syms T real
    Gc = int(expm(A*t)*B*B'*expm(A'*t), t, 0, T); %Computing LTI Controllability Grammian
    u_min = B'*expm(A'*(T-t))*pinv(Gc)*delta_x; %Computing minimum norm input
    u_min = subs(u_min, T, T_end); %Substituting in Final Time
end