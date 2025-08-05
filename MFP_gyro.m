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

% IMU_DataBase_Gen
dt=20;
K=1; %每K个dt做一次重采样，文中说K*dt=100ms
N=length(A);
% N=min(10*60*1000/20,N);
clear Watch_xyz_Geo M_Watch G_Watch
%% Orientation Hyper-Parameters
Enable_DB=  0  ;
Enable_Magnet = 0  ;
Enable_Gravity =  0  ;
k_M=.1*Enable_Magnet; 
k_G=.1*Enable_Gravity;
k_A=.99;%-k_M-k_G;
%% Loc HyperParam
N_P_O=30;
N_P_Kill=20;
N_P=N_P_O;
P_L=zeros(3,3,N_P); %Particles存储的位置信息
% 第一个维度：是Location三个时间点，1为现在，2为上一时刻，3为上上时刻。
% 第二个维度：3是Location三个维度
% 第三个维度：N_P，表示指的是哪个Particle
P_D=zeros(N_P,1);% Drift信息
P_A=zeros(N_P,3); % Particles存储的加速度信息
P_Score=ones(N_P,1); % Particles的打分
PF_noise=0;
tic
%% 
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
t1=o1-ceil(Thres_Time/dt)
t2=o1;
% if norm(mean(A(1:floor(1000/dt),5:7)))>=.1
%     disp('初始状态不静止（最开始的几秒）')
%     pause()
% end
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
%% Preset
tic
M_Watch=A(:,8:10)./power(sum(power(A(:,8:10),2),2),.5);
G_Watch=A(:,2:4)./power(sum(power(A(:,2:4),2),2),.5);
clear loss Loc_Error Loc Ori_Error
Loc=[];
db_used=0;
%% Main Loop !!!@#%$^^$$#@$@$#%&#%#$^%&%$#@#$%^&*&^(*&^%$#@
count=1;
db_record=[];
for o1=t1+1 : K : N
    count=count+1;
    %% Complementary Filter
    Watch_xyz_Geo(:,:,count)=MFP_CFilter(Watch_xyz_Geo(:,:,count-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_init, Enable_Gravity, Enable_Magnet, k_G, k_M, k_A, K*dt);
    %% 计算Error
    q_MUSE=quaternion(rotm2quat(Watch_xyz_Geo(:,:,count)));
    q_VR=quaternion(A(o1,17:20));
    Ori_Error(count)=rad2deg(dist(q_MUSE, q_VR));
    %% Printer
    if ~mod(count,1000)
        disp('--------------------------------------------------')
        fprintf('Gyro Only Round %d/%d \n ',o1,N)
        fprintf('已处理时间：%f min\n',o1*20/1000/60)
        fprintf('已处理时间：%f sec\n',o1*20/1000)
        toc
        fprintf('Ori Error=%f°\n',Ori_Error(count))
        fprintf('Mean_Ori_Error=%f°\n',mean(Ori_Error))
        disp('--------------------------------------------------')
    end
end
%% Result Demo
disp('--------------------------------------------------')
fprintf('%d min Mean Ori Error = %f °\n',round(N*dt/1000/60/2),mean(Ori_Error(1:round(N/K/2))))
fprintf('%d min Mean Ori Error = %f °\n',round(N*dt/1000/60),mean(Ori_Error))
fprintf('Total time: %f min\n',N*dt/1000/60)
plot(Ori_Error)
fprintf('Gravity_Error=%f °\n',mean(Error_Grav))
fprintf('Magnet_Error=%f °\n',mean(Error_Mag))
fprintf('Enable_Magnet=%f\n',Enable_Magnet)
fprintf('Enable_Gravity=%f\n',Enable_Gravity)
fprintf('Mean_Velocity=%f m/s\n',Mean_Velocity)
% fprintf('Static_Clip_Count: %d\n',static_clip_count)
% fprintf('Static_Rate: %f \n',sum(is_static)/N)
% fprintf('Effective_Static_Rate: %f \n',effective_static_rate)
fprintf('k_A=%f\n',k_A)
fprintf('k_M=%f\n',k_M)
fprintf('k_G=%f\n',k_G)
disp('--------------------------------------------------')
beep