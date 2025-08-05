%% MDR Unicomp 重新投 Mobicom，为AOE打造的CF版baseline
%% Sensors MDPI: An Adaptive Orientation Estimation Method for Magnetic and Inertial Sensors in the Presence of Magnetic Disturbances
%% 核心思路：通过 磁力大小的波动 和 磁力方向与重力方向的夹角的波动 来检测磁力扭曲严重性 并给出扭曲系数 以调节磁力计权重
format long
disp(size(A))
% disp('Columns of the dataset:')
% disp('1: Timestamp')
% disp('2-4: Accelerometer')
% disp('5-7: Gyroscope')
% disp('8-10: Magnetometer')
% disp('11-13: Position Groundtruth')
% disp('14-16: Orientation Groundtruth in the form of rotation vector')
% disp('17-20: Orientation Groundtruth in the form of quaterion')

dt=20;
K=1;
K_gyro=1;
K_cali=1;
N=length(A);
Krecord=zeros(N,1);
clear Watch_xyz_Geo M_Watch G_Watch
%% Orientation Hyper-Parameters
Enable_DB=  0 ;
Enable_Magnet = 1  ;
Enable_Gravity =  1  ;
% k_M=.003*Enable_Magnet; 
% k_G=.015*Enable_Gravity;
k_A=.99; %-k_M-k_G;
Thres_Time=1000; %判断重力是否可用的时间阈值，单位：毫秒
Thres_Grav=0.3; %判断重力是否可用的强度阈值，单位：m/s^2
%% 找到第一个静止区间，计算平均加速度作为重力，计算平均磁力作为地磁
o1=0;
found=0;
while o1<=N && ~found
    o1=o1+1;
    static(o1)=(norm(A(o1,2:4))-9.8)<Thres_Grav;
    if o1>(ceil(Thres_Time/dt)+1)
        if ~sum(1-static((o1-ceil(Thres_Time/dt)):o1))
            found=1;
        end
    end
end
if ~found
    fprintf('阈值：%d ms，找不到静止区间\n',Thres_Time)
end
t1=o1-ceil(Thres_Time/dt)
t2=o1;
Grav_Watch_init=mean(A(t1:t2,2:4));
Mag_Watch_init=mean(A(t1:t2,8:10));
Mag_Watch_init=Mag_Watch_init./norm(Mag_Watch_init);
Gravity_Intensity=norm(Grav_Watch_init);
Grav_Watch_init=Grav_Watch_init./norm(Grav_Watch_init);
x_init=Mag_Watch_init-sum(Grav_Watch_init.*Mag_Watch_init)*Grav_Watch_init;
x_init=x_init./norm(x_init); %x轴指地理坐标系在芯片坐标系下的矢量
z_init=-Grav_Watch_init;
y_init=cross(z_init,x_init);
Geo_xyz_Watch_init=[x_init;y_init;z_init]; %地理坐标系三个轴在芯片坐标系下的表示
Watch_xyz_Geo_init=Geo_xyz_Watch_init^-1; %右右右右右右右乘于芯片坐标系下的任意矢量，便得到该矢量在地理坐标系的表示
M_Geo_init=Mag_Watch_init*Watch_xyz_Geo_init;
Watch_xyz_Geo(:,:,1)=Watch_xyz_Geo_init; % init：initial（初始）
q_MUSE=quaternion(rotm2quat(Watch_xyz_Geo(:,:,1)));
q_VR=quaternion(A(1,17:20));
Ori_Error=rad2deg(dist(q_MUSE, q_VR));
mag_norm_0=mean(power(sum(power(M(t1:t2,2:4),2),2),.5));
dip_angle_0=rad2deg(acos(sum(Grav_Watch_init.*Mag_Watch_init)));
%% Preset
tic
M_Watch=A(:,8:10)./power(sum(power(A(:,8:10),2),2),.5);
G_Watch=A(:,2:4)./power(sum(power(A(:,2:4),2),2),.5);
clear loss Loc_Error Loc
Loc=[A(t1-1,11:13);A(t1,11:13)];
db_used=0;
lambda_record=zeros(floor((N-t1)/K),1);
%% Main Loop 
r=1;
count=1;
% loc_count=2;
% db_record=[];
for o1=t1+1 : K : N
    r=r+1;
    count=count+1;
    %% AOE
    mag_norm=norm(M(o1,2:4));
    dip_angle=rad2deg(acos(sum(A(o1,2:4)/norm(A(o1,2:4)).*A(o1,8:10))));
    lambda_1=min(abs(mag_norm-mag_norm_0)/mag_norm_0,1);
    lambda_2=min(abs(dip_angle-dip_angle_0)/20,1);
    lambda=(lambda_1+lambda_2)/2;
    lambda_record(r,1)=lambda;
%     lambda=0;
    %% Complementary Filter
    temp=1;
    if ~mod(r, K_gyro)
        if ~mod(r, K_cali)
            Krecord(o1)=911;
            Watch_xyz_Geo(:,:,count)=MFP_CFilter(Watch_xyz_Geo(:,:,count-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_init, Enable_Gravity, Enable_Magnet, k_G, k_M*(1-lambda), k_A, K_gyro*dt);
        else 
            Krecord(o1)=910;
            Watch_xyz_Geo(:,:,count)=MFP_CFilter(Watch_xyz_Geo(:,:,count-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_init, 0, 0, 0, 0, k_A, K_gyro*dt);
        end
    else
        if ~mod(r, K_cali)
            Krecord(o1)=901;
            Watch_xyz_Geo(:,:,count)=MFP_CFilter(Watch_xyz_Geo(:,:,count-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_init, Enable_Gravity, Enable_Magnet, k_G, k_M*(1-lambda), 0, 0);
        else
            temp=0;
            count=count-1;
        end
    end

    %% 计算Error
    if temp
%         q_MUSE=quaternion(rotm2quat(Watch_xyz_Geo(:,:,count)));
%         q_VR=quaternion(A(o1,17:20));
        Ori_Error(count)=rad2deg(acos((sum(real(eig(Watch_xyz_Geo(:,:,count)*quat2rotm(A(count,17:20)).')))-1)/2));
%         Ori_Error(count)=rad2deg(dist(q_MUSE, q_VR));
    %     Loc_Error(loc_count)=norm(Loc(loc_count,:)-A(o1,11:13));
    end
    %% Printer
    if ~mod(r,1000)
        disp('--------------------------------------------------')
        fprintf('Complementary Filter & Particle Filter Round %d/%d \n ',o1,N)
        fprintf('已处理时间：%f min\n',o1*20/1000/60)
        fprintf('已处理时间：%f sec\n',o1*20/1000)
        toc
        fprintf('Ori Error=%f°\n',Ori_Error(count))
        fprintf('Mean_Ori_Error=%f°\n',mean(Ori_Error))
%         fprintf('Loc Error=%fm\n',Loc_Error(loc_count))
%         fprintf('Mean_Loc_Error=%fm\n',mean(Loc_Error))
        disp('--------------------------------------------------')
    end
end%% Result Demo
disp('--------------------------------------------------')
        toc
% fprintf('%d min Mean Ori Error = %f\n',round(N*dt/1000/60/2),mean(Ori_Error(1:round(N/K/2))))
fprintf('%d min Mean Ori Error = %f\n',round(N*dt/1000/60),mean(Ori_Error))
fprintf('Total time: %f min\n',N*dt/1000/60)
plot(Ori_Error)
fprintf('Gravity_Error=%f °\n',mean(Error_Grav))
fprintf('Magnet_Error=%f °\n',mean(Error_Mag))
fprintf('Enable_Magnet=%f\n',Enable_Magnet)
fprintf('Enable_Gravity=%f\n',Enable_Gravity)
fprintf('Mean_Velocity=%f m/s\n',Mean_Velocity)
fprintf('k_A=%f\n',k_A)
fprintf('k_M=%f\n',k_M)
fprintf('k_G=%f\n',k_G)
fprintf('λ均值：%f\n',mean(lambda_record))
disp('--------------------------------------------------')
% end
beep