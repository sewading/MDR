function R=Euler_Rotation(theta_x,theta_y,theta_z)
    cosn1=cos(theta_x*pi()/180);
    sine1=sin(theta_x*pi()/180);
    cosn2=cos(theta_y*pi()/180);
    sine2=sin(theta_y*pi()/180);
    cosn3=cos(theta_z*pi()/180);
    sine3=sin(theta_z*pi()/180);
    R1=[1,0,0;
            0,cosn1,-sine1;
            0,sine1,cosn1];
    R2=[cosn2,0,sine2;
            0,1,0;
            -sine2,0,cosn2];
    R3=[cosn3,-sine3,0;
            sine3,cosn3,0;
            0,0,1];
    R=R2*R1*R3;
end