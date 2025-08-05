%% MUSE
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
K=1; %每K个dt做一次重采样，文中说K*dt=100ms
N=length(A);
clear Watch_xyz_Geo M_Watch G_Watch
%% Orientation Hyper-Parameters
Enable_DB=  1  ;
Enable_Magnet = 1  ; 
Enable_Gravity =  1  ;
k_M=.01*Enable_Magnet; 
k_G=.01*Enable_Gravity;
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
tic
PF_noise=0;
%% Point Cloud 生成
disp('Generating Point Cloud......')
Cloud=Armtrack_Cloud_Gen(A,0,pi/20)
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
%% Point Cloud 处理
% if ~exist('Key_List') || ~exist('Key_List_Num')
Key_List=keys(Cloud); %欧拉角
N_K=length(Key_List);
clear Key_List_Num
for o1=1:N_K
    temp=str2num(cell2mat(Key_List(o1))).';
    Key_List_Num(o1,1)=temp(1);
    Key_List_Num(o1,2)=temp(2);
    Key_List_Num(o1,3)=temp(3);
    if ~mod(o1,10000)
        fprintf('Processing Key List for Point Cloud, Round %d/%d\n',o1,N_K)
    end
end
%% Preset
tic
clear loss Loc_Error Loc Ori_Error
Ori_Error=zeros(length(t1+1 : K : N)+1,1);
Loc_Error=zeros(length(t1+1 : K : N)+1,1);
Loc=A(1,11:13);
%% Main Loop !!!@#%$^^$$#@$@$#%&#%#$^%&%$#@#$%^&*&^(*&^%$#@
r=1;
for o1=t1+1 : K : N
    r=r+1;
    %% Complementary Filter
    if abs(norm(A(o1,2:4))-9.8)<0.3
        Enable_Gravity=1;
    else
        Enable_Gravity=0;
    end
    Watch_xyz_Geo(:,:,r)=MFP_CFilter(Watch_xyz_Geo(:,:,r-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_init, Enable_Gravity, Enable_Magnet, k_G, k_M, k_A, K*dt);
    %% Particle Filter
    P_L0=P_L; %保存此时的粒子群
    [Loc(r,:),P_L]=MFP_PFilter(P_L0, Watch_xyz_Geo(:,:,r), A(o1,2:4), N_P_O, N_P_Kill, N_K, Cloud, Key_List, Key_List_Num, K*dt, PF_noise);
    %% 计算Error
    Ori_Error(r)=rad2deg(acos((sum(diag(Watch_xyz_Geo(:,:,r)*quat2rotm(A(o1,17:20)).'))-1)/2));
    Loc_Error(r)=norm(Loc(r,:)-A(o1,11:13));
    %% Printer
    if ~mod(r,1000)
        disp('--------------------------------------------------')
        fprintf('Complementary Filter & Particle Filter Round %d/%d \n ',o1,N)
        fprintf('已处理时间：%f min\n',o1*20/1000/60)
        fprintf('已处理时间：%f sec\n',o1*20/1000)
        toc
        fprintf('Ori Error=%f°\n',Ori_Error(r))
        fprintf('Mean_Ori_Error=%f°\n',mean(Ori_Error))
        fprintf('Loc Error=%fm\n',Loc_Error(r))
        fprintf('Mean_Loc_Error=%fm\n',mean(Loc_Error))
        disp('--------------------------------------------------')
    end
end
%% Result Demo
disp('--------------------------------------------------')
fprintf('总时长：%4.2f 分钟\n',N*dt/1000/60)
fprintf('Ori误差：%5.2f°\n',mean(Ori_Error))
fprintf('Loc误差：%1.3fm\n',mean(Loc_Error))
fprintf('Gravity_Error=%f °\n',mean(Error_Grav))
fprintf('Magnet_Error=%f °\n',mean(Error_Mag))
fprintf('Enable_Magnet=%f\n',Enable_Magnet)
fprintf('Enable_Gravity=%f\n',Enable_Gravity)
fprintf('Mean_Velocity=%f m/s\n',Mean_Velocity)
fprintf('k_A=%f\n',k_A)
fprintf('k_M=%f\n',k_M)
fprintf('k_G=%f\n',k_G)
disp('--------------------------------------------------')
beep