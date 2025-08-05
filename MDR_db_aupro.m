%% MDR pro4 版本，
% 一个循环跑两次CF+PF：先用初始的Anchor给CF拿Ori，再用该Ori给PF拿Loc，再拿Loc给DB得到Anchor，再拿新Anchor走一遍CF，PF。
% 加入了 Adaptive Updating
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
K=1;
K_gyro=1;
K_cali=20;
K_pf=5; %每K个dt做一次重采样，文中说K*dt=100ms
N=length(A);
% N=min(10*60*1000/20,N);
clear Ori M_Watch G_Watch
%% Orientation Hyper-Parameters
Enable_DB=  1 ;
Enable_Magnet = 1  ; 
Enable_Gravity =  1  ;
k_M=.1*Enable_Magnet; 
k_G=.1*Enable_Gravity;
k_A=.99;%-k_M-k_G;
%% Loc HyperParam
N_P_O=30;
N_P_Kill=20;
N_P=N_P_O;
P_L=zeros(3,3,N_P); %Particles存储的位置信息
for o1=1:N_P
    P_L(:,:,o1)=[A(1,11:13);A(1,11:13);A(1,11:13)];
end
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
Cloud=Armtrack_Cloud_Gen(A,0,pi/10)

%% DataBase Initialization
if Enable_DB
    prec=0.08;
    x0=min(A(:,11)); x0=x0-mod(x0,prec);
    y0=min(A(:,12)); y0=y0-mod(y0,prec);
    z0=min(A(:,13)); z0=z0-mod(z0,prec);
    x1=max(A(:,11)); x1=x1-mod(x1,prec)+prec;
    y1=max(A(:,12)); y1=y1-mod(y1,prec)+prec;
    z1=max(A(:,13)); z1=z1-mod(z1,prec)+prec;
    nx=max(0,ceil(x1/prec))-min(0,ceil(x0/prec))+2;
    ny=max(0,ceil(y1/prec))-min(0,ceil(y0/prec))+2;
    nz=max(0,ceil(z1/prec))-min(0,ceil(z0/prec))+2;
    db=zeros(nx,ny,nz,3);
    db_magnitude=zeros(nx,ny,nz);
    db_count=zeros(nx,ny,nz);
    dp_count=zeros(N,1);
    %% DataBase GroundTruth
    noise=0;
    db_0=zeros(nx,ny,nz,3);
    db_magnitude_0=zeros(nx,ny,nz);
    db_count_0=zeros(nx,ny,nz);
    for o1=1:N
        x=A(o1,11)+noise*(2*rand()-1); x=max(x0,x); x=min(x1,x); x=round((x-x0)/prec)+1; 
        y=A(o1,12)+noise*(2*rand()-1); y=max(y0,y); y=min(y1,y); y=round((y-y0)/prec)+1; 
        z=A(o1,13)+noise*(2*rand()-1); z=max(z0,z); z=min(z1,z); z=round((z-z0)/prec)+1; 
        ori=quat2rotm(A(o1,17:20));
        mag=A(o1,8:10)*ori;
        magnitude=power(sum(power(M(o1,2:4),2),2),.5);
        db_count_0(x,y,z)=db_count_0(x,y,z)+1;
        db_0(x,y,z,1)=db_0(x,y,z,1)+mag(1);
        db_0(x,y,z,2)=db_0(x,y,z,2)+mag(2);
        db_0(x,y,z,3)=db_0(x,y,z,3)+mag(3);
        db_magnitude_0(x,y,z)=db_magnitude_0(x,y,z)+magnitude;
    end
    % sum(sum(sum(db_count>0)))
end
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
if ~found
    fprintf('阈值：%d ms，找不到静止区间\n',Thres_Time)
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
Ori(:,:,1)=Watch_xyz_Geo_init; % init：initial（初始）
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
% end
%% Preset
tic
M_Watch=A(:,8:10)./power(sum(power(A(:,8:10),2),2),.5);
G_Watch=A(:,2:4)./power(sum(power(A(:,2:4),2),2),.5);
clear loss Loc_Error Loc Ori_Error
Loc=[A(1,11:13);zeros(length(t1+1 : K : N),3)];
db_used=zeros(length(t1+1 : K : N),1);
dataPointError=zeros(length(t1+1 : K : N)+1,1);
culmulativeAngularVelocity=0;
Ori_Error=zeros(length(t1+1 : K : N)+1,1);
Loc_Error=zeros(length(t1+1 : K : N)+1,1);
Loc=[A(t1-1,11:13);A(t1,11:13)];
db_used=0;
%% DB参数
avx1=0;
avx2=1;
avy1=1;
avy2=0.01;
culmativeRatio= 0.95;
%% Main Loop !!!@#%$^^$$#@$@$#%&#%#$^%&%$#@#$%^&*&^(*&^%$#@
r=1;
loc_count=2;
res_count=1;
% db_record=[];
for o1=t1+1 : K : N
    Ori0=quat2rotm(A(o1,17:20));
    r=r+1;
%     %% DB Inquiry
%     if Enable_DB %是否使用DB
%         loc_now=((K_pf+res_count)*Loc(loc_count,:)-res_count*Loc(loc_count-1,:))/K_pf;
%         
% %         assert((res_count/K_pf)-0.01<=(loc_now-Loc(loc_count,:))/(Loc(loc_count,:)-Loc(loc_count-1,:)))
% %         assert((res_count/K_pf)+0.01>=(loc_now-Loc(loc_count,:))/(Loc(loc_count,:)-Loc(loc_count-1,:)))
%         
%         x=loc_now(1); x=max(x0,x); x=min(x1,x); x=round((x-x0)/prec)+1; 
%         y=loc_now(2); y=max(y0,y); y=min(y1,y); y=round((y-y0)/prec)+1; 
%         z=loc_now(3); z=max(z0,z); z=min(z1,z); z=round((z-z0)/prec)+1; 
%         %     [x,y,z]
%         if db_count(x,y,z)
%             db_used=db_used+1;
%             % M_Geo_DB=[db_0(x,y,z,1),db_0(x,y,z,2),db_0(x,y,z,3)];
%             M_Anchor_Geo=[db(x,y,z,1),db(x,y,z,2),db(x,y,z,3)];
%             M_Anchor_Geo=M_Anchor_Geo./norm(M_Anchor_Geo);
%         else
%             M_Anchor_Geo=M_Geo_init;
%         end
%     else
%         M_Anchor_Geo=M_Geo_init;
%     end
    %% Complementary Filter
    if ~mod(r, K_cali)
        Ori(:,:,r)=MFP_CFilter(Ori(:,:,r-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_init, Enable_Gravity, Enable_Magnet, k_G, k_M, k_A, K*dt);
    else
        Ori(:,:,r)=MFP_CFilter(Ori(:,:,r-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_init, 0, 0, k_G, k_M, k_A, K*dt);
    end
%     %% 对比Orientation的结果和GroundTruth计算Error
%     q_MUSE=quaternion(rotm2quat(Watch_xyz_Geo(:,:,count)));
%     q_VR=quaternion(A(o1,17:20));
    
    %% Particle Filter
    if ~mod(r, K_pf)
        loc_count=loc_count+1;
        P_L0=P_L; %保存此时的粒子群
        [Loc(loc_count,:),P_L]=MFP_PFilter(P_L0, Ori(:,:,r), A(o1,2:4), N_P_O, N_P_Kill, N_K, Cloud, Key_List, Key_List_Num, K_pf*dt, PF_noise);
    end
    %% Data Base 
    if Enable_DB %是否使用DB
        for o2=1:Enable_DB
        %%
            x=Loc(loc_count,1); x=max(x0,x); x=min(x1,x); x=round((x-x0)/prec)+1; 
            y=Loc(loc_count,2); y=max(y0,y); y=min(y1,y); y=round((y-y0)/prec)+1; 
            z=Loc(loc_count,3); z=max(z0,z); z=min(z1,z); z=round((z-z0)/prec)+1; 
            %     [x,y,z]
            if db_count(x,y,z)
                db_used=db_used+1;
%                 M_Geo_DB=[db_0(x,y,z,1),db_0(x,y,z,2),db_0(x,y,z,3)];
                M_Geo_DB=[db(x,y,z,1),db(x,y,z,2),db(x,y,z,3)];
                M_Geo_DB=M_Geo_DB./norm(M_Geo_DB);
                
                %% Complementary Filter 2
                if ~mod(r,K_cali)
                    Ori(:,:,r)=MFP_CFilter(Ori(:,:,r-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_DB, Enable_Gravity, Enable_Magnet, k_G, k_M, k_A, K*dt);
                else
                    Ori(:,:,r)=MFP_CFilter(Ori(:,:,r-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_DB, 0, 0, k_G, k_M, k_A, K*dt);
                end

%                 q_b_Mag=quaternion(rotm2quat(ori_before_mag));
%                 q_a_Mag=quaternion(rotm2quat(ori_after_mag));
%                 q_VR=quaternion(A(o1,17:20));
%                 temp=rad2deg(dist(q_a_Mag, q_VR))-rad2deg(dist(q_b_Mag, q_VR));
%                 db_record=[db_record;[count,o1,temp]];

%% Particle Filter 2
                if ~mod(r, K_pf)
%                     loc_count=loc_count+1;
                    P_L0=P_L; %保存此时的粒子群
                    [Loc(loc_count,:),P_L]=MFP_PFilter(P_L0, Ori(:,:,r), A(o1,2:4), N_P_O, N_P_Kill, N_K, Cloud, Key_List, Key_List_Num, K_pf*dt, PF_noise);
                end
            end
        end
        %% DB Update
        x=Loc(loc_count,1); x=max(x0,x); x=min(x1,x); x=round((x-x0)/prec)+1;
        y=Loc(loc_count,2); y=max(y0,y); y=min(y1,y); y=round((y-y0)/prec)+1;
        z=Loc(loc_count,3); z=max(z0,z); z=min(z1,z); z=round((z-z0)/prec)+1;
        mag=A(o1,8:10)*Ori(:,:,r);
        mag=mag./norm(mag);
         culmulativeAngularVelocity=culmulativeAngularVelocity*culmativeRatio+(1-culmativeRatio)*norm(A(o1,5:7));
        if culmulativeAngularVelocity>avx2
            updateRatio=avy2;
        else
            if culmulativeAngularVelocity<avx1
                updateRatio=1;
            else
                updateRatio=(avx2-culmulativeAngularVelocity)/(avx2-avx1)*(1-avy2)+avy2;
            end
        end
        mag=mag*updateRatio;
        db(x,y,z,1)=db(x,y,z,1)*0.99+mag(1);
        db(x,y,z,2)=db(x,y,z,2)*0.99+mag(2);
        db(x,y,z,3)=db(x,y,z,3)*0.99+mag(3);
        db_count(x,y,z)=db_count(x,y,z)+1;
    end
    %% 计算Error
    Ori_Error(r)=rad2deg(acos((sum(diag(Ori(:,:,r)*Ori0.'))-1)/2));
    Loc_Error(r)=norm(Loc(loc_count,:)-A(o1,11:13));
    %% Printer
    if ~mod(r,1000)
        disp('--------------------------------------------------')
        fprintf('Complementary Filter & Particle Filter Round %d/%d \n ',o1,N)
        fprintf('已处理时间：%f min\n',o1*20/1000/60)
        fprintf('已处理时间：%f sec\n',o1*20/1000)
        toc
        fprintf('Ori Error=%f°\n',Ori_Error(r))
        fprintf('Mean_Ori_Error=%f°\n',mean(Ori_Error))
        fprintf('Loc Error=%fm\n',Loc_Error(loc_count))
        fprintf('Mean_Loc_Error=%fm\n',mean(Loc_Error))
        disp('--------------------------------------------------')
    end
%     Acc_Geo(r,:)=A(o1,2:4)*Watch_xyz_Geo(:,:,r);
%     if ~mod(r,1000)
%         MFP_verify_db
%         pause
%     end
end
%% 验证db
if Enable_DB
    db_used
%     dp_count(N)
    fprintf('custom db size: %d\n',sum(sum(sum(db_count>=1))))
    fprintf('groundtruth db size: %d\n',sum(sum(sum(db_count_0>=1))))
    temp=sum(sum(sum((db_count_0>=1).*(db_count>=1))));
    fprintf('overlapping size: %d\n',temp)
    Error_DB=Inf*ones(temp-1,1);
    count=0;
    for o1=1:nx
        for o2=1:ny
            for o3=1:nz
                if db_count(o1,o2,o3)&&db_count_0(o1,o2,o3)
                    count=count+1;
                    mag(1,1)=db(o1,o2,o3,1);
                    mag(1,2)=db(o1,o2,o3,2);
                    mag(1,3)=db(o1,o2,o3,3);
                    mag0(1,1)=db_0(o1,o2,o3,1);
                    mag0(1,2)=db_0(o1,o2,o3,2);
                    mag0(1,3)=db_0(o1,o2,o3,3);
                    mag=mag./norm(mag);
                    mag0=mag0./norm(mag0);
                    Error_DB(count,1)=acos(sum(mag.*mag0));
                end
            end
        end
    end
    fprintf('DataBase average error: %f\n',rad2deg(mean(Error_DB)))
    for o1=N:-1:1
        if dp_count(o1)
            break
        else
            dp_count(o1)=[];
        end
    end
%     for o1=1:10
%         dp_count=smooth(dp_count);
%     end
%     plot(dp_count)
end
disp('--------------------------------------------------')
%% 静止区间计数
is_static=zeros(N,1);
starting=[];
ending=[];
for o1=1:N
    is_static(o1)=abs(norm(A(o1,2:4))-Gravity_Intensity)<Thres_Grav;
end
for o1=2:N
    if is_static(o1) && ~is_static(o1-1)
        starting=[starting;o1];
    end
    if ~is_static(o1) && is_static(o1-1)
        ending=[ending;o1];
    end
end
if is_static(1)
    if ~isempty(ending)
        ending(1)=[];
    end
end
if length(ending)>length(starting)
    ending=ending(1:length(starting));
end
if length(ending)<length(starting)
    starting=starting(1:length(ending));
end
assert(length(ending)==length(starting))
static_clip_count=sum((ending-starting)>=ceil(Thres_Time/dt));
effective_static_rate=sum((ending-starting).*((ending-starting)>=ceil(Thres_Time/dt)))/N;
%% Result Demo
disp('--------------------------------------------------')
fprintf('%d min Mean Ori Error = %f\n',round(N*dt/1000/60/2),mean(Ori_Error(1:round(N/K/2))))
fprintf('%d min Mean Ori Error = %f\n',round(N*dt/1000/60),mean(Ori_Error))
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
mean(Loc_Error(1:round(length(Loc_Error)/2)))
mean(Loc_Error)
disp('--------------------------------------------------')
% if Enable_DB
%     mean(db_record(:,3))
%     disp('--------------------------------------------------')
% end
Intensity_average=mean(power(sum(power(M(:,2:4),2),2),.5))
beep