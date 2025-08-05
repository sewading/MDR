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
Enable_DB=  1  ;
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

%% DataBase Initialization (点存储模式)
if Enable_DB
    N_infer=8;
    R_infer=0.09;
    R_merge=0.03;
    db_index_prec=0.1; %db_index_prec 务必是 db0_prec 的整数倍
    db0_prec=0.05;
    
    x0=min(A(:,11)); x0=x0-mod(x0,db_index_prec)-db_index_prec;
    y0=min(A(:,12)); y0=y0-mod(y0,db_index_prec)-db_index_prec;
    z0=min(A(:,13)); z0=z0-mod(z0,db_index_prec)-db_index_prec;
    x1=max(A(:,11)); x1=x1-mod(x1,db_index_prec)+db_index_prec;
    y1=max(A(:,12)); y1=y1-mod(y1,db_index_prec)+db_index_prec;
    z1=max(A(:,13)); z1=z1-mod(z1,db_index_prec)+db_index_prec;
%     nx=max(0,ceil(x1/db_index_prec))-min(0,ceil(x0/db_index_prec))+1;
%     ny=max(0,ceil(y1/db_index_prec))-min(0,ceil(y0/db_index_prec))+1;
%     nz=max(0,ceil(z1/db_index_prec))-min(0,ceil(z0/db_index_prec))+1;
    nx=round((x1-x0)/db_index_prec)+1;
    ny=round((y1-y0)/db_index_prec)+1;
    nz=round((z1-z0)/db_index_prec)+1;
    ruler=[x0,y0,z0,x1,y1,z1,nx,ny,nz,db_index_prec];
    db=cell(nx,ny,nz); %db初始化
    dp_count=0;
    %% DataBase GroundTruth
    noise=0;
    nx0=round((x1-x0)/db0_prec)+1;
    ny0=round((y1-y0)/db0_prec)+1;
    nz0=round((z1-z0)/db0_prec)+1;
    db_0=zeros(nx0,ny0,nz0,3);
    db_count_0=zeros(nx0,ny0,nz0);
    for o1=1:N
        x=A(o1,11)+noise*(2*rand()-1); x=max(x0,x); x=min(x1,x); x=round((x-x0)/db0_prec)+1; 
        y=A(o1,12)+noise*(2*rand()-1); y=max(y0,y); y=min(y1,y); y=round((y-y0)/db0_prec)+1; 
        z=A(o1,13)+noise*(2*rand()-1); z=max(z0,z); z=min(z1,z); z=round((z-z0)/db0_prec)+1; 
        ori=quat2rotm(A(o1,17:20));
        mag=A(o1,8:10)*ori;
        db_count_0(x,y,z)=db_count_0(x,y,z)+1;
        db_0(x,y,z,1)=db_0(x,y,z,1)+mag(1);
        db_0(x,y,z,2)=db_0(x,y,z,2)+mag(2);
        db_0(x,y,z,3)=db_0(x,y,z,3)+mag(3);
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
Loc=[];
db_used=0;
%% Main Loop !!!@#%$^^$$#@$@$#%&#%#$^%&%$#@#$%^&*&^(*&^%$#@
count=1;
% db_record=[];
for o1=t1+1 : K : N
    count=count+1;
    %% Complementary Filter
    Watch_xyz_Geo(:,:,count)=MFP_CFilter(Watch_xyz_Geo(:,:,count-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_init, Enable_Gravity, Enable_Magnet, k_G, k_M, k_A, K*dt);
    %% Particle Filter
    P_L0=P_L; %保存此时的粒子群
    [Loc(count,:),P_L]=MFP_PFilter(P_L0, Watch_xyz_Geo(:,:,count), A(o1,2:4), N_P_O, N_P_Kill, N_K, Cloud, Key_List, Key_List_Num, K*dt, PF_noise);
    %% Data Base 
    if Enable_DB %是否使用DB
        %% DB Inquiry
        for o2=1:Enable_DB
            x=Loc(count,1); x=max(x0,x); x=min(x1,x); %x=round((x-x0)/db_index_prec)+1;
            y=Loc(count,2); y=max(y0,y); y=min(y1,y); %y=round((y-y0)/db_index_prec)+1;
            z=Loc(count,3); z=max(z0,z);  z=min(z1,z); %z=round((z-z0)/db_index_prec)+1;
            [M_Geo_DB, used]=DB_Inquiry(ruler, x,y,z, db, R_infer, N_infer);
            if used
                db_used=db_used+1;
                M_Geo_DB=M_Geo_DB./norm(M_Geo_DB);
                %% Complementary Filter 2
                Watch_xyz_Geo(:,:,count)=MFP_CFilter(Watch_xyz_Geo(:,:,count-1), A(o1,2:4), A(o1,5:7), A(o1,8:10), M_Geo_DB, Enable_Gravity, Enable_Magnet, k_G, k_M, k_A, K*dt);
                %% Particle Filter 2
                [Loc(count,:),P_L]=MFP_PFilter(P_L0, Watch_xyz_Geo(:,:,count), A(o1,2:4), N_P_O, N_P_Kill, N_K, Cloud, Key_List, Key_List_Num, K*dt, PF_noise);
            end
        end
        %% DB Update
        x=Loc(count,1); x=max(x0,x); x=min(x1,x); %x=round((x-x0)/db_index_prec)+1;
        y=Loc(count,2); y=max(y0,y); y=min(y1,y); %y=round((y-y0)/db_index_prec)+1;
        z=Loc(count,3); z=max(z0,z);  z=min(z1,z); %z=round((z-z0)/db_index_prec)+1;
        mag=A(o1,8:10)*Watch_xyz_Geo(:,:,count);
        mag=mag./norm(mag);
        [db, merged ,dp_count]=DB_Update(ruler,x,y,z,mag,db,dp_count,R_merge);
%         db(x,y,z,1)=db(x,y,z,1)*0.99+mag(1);
%         db(x,y,z,2)=db(x,y,z,2)*0.99+mag(2);
%         db(x,y,z,3)=db(x,y,z,3)*0.99+mag(3);
%         db_count(x,y,z)=db_count(x,y,z)+1;
%             db_count(x,y,z)=db_count(x,y,z)+1;
    end
    %% 计算Error
    q_CF=quaternion(rotm2quat(Watch_xyz_Geo(:,:,count)));
    q_VR=quaternion(A(o1,17:20));
    Ori_Error(count)=rad2deg(dist(q_CF, q_VR));
    Loc_Error(count)=norm(Loc(count,:)-A(o1,11:13));
    %% Printer
    if ~mod(count,1000)
        disp('--------------------------------------------------')
        fprintf('Complementary Filter & Particle Filter Round %d/%d \n',o1,N)
        fprintf('已处理时间：%f min\n',o1*20/1000/60)
        fprintf('已处理时间：%f sec\n',o1*20/1000)
        toc
        fprintf('Ori Error=%f°\n',Ori_Error(count))
        fprintf('Mean_Ori_Error=%f°\n',mean(Ori_Error))
        fprintf('Loc Error=%fm\n',Loc_Error(count))
        fprintf('Mean_Loc_Error=%fm\n',mean(Loc_Error))
        disp('--------------------------------------------------')
    end
    Acc_Geo(count,:)=A(o1,2:4)*Watch_xyz_Geo(:,:,count);
end
%% 验证db
if Enable_DB
    fprintf('Database used: %d / %d\n',db_used,r)
    fprintf('Datapoint count: %d / %d\n',dp_count)
%     fprintf('custom db size: %d\n',sum(sum(sum(db_count>=1))))
    fprintf('groundtruth db size: %d\n',sum(sum(sum(db_count_0>=1))))
%     temp=sum(sum(sum((db_count_0>=1).*(db_count>=1))));
%     fprintf('overlapping size: %d\n',temp)
    Error_DB=zeros(dp_count,1);
    count=0;
    for o1=1:nx
        for o2=1:ny
            for o3=1:nz
                sub_list=db{o1,o2,o3};
                for o4=1:size(sub_list,1)
                    x=sub_list(o4,1);
                    y=sub_list(o4,2);
                    z=sub_list(o4,3);
                    x=max(x0,x); x=min(x1,x); x=round((x-x0)/db0_prec)+1;
                    y=max(y0,y); y=min(y1,y); y=round((y-y0)/db0_prec)+1;
                    z=max(z0,z);  z=min(z1,z); z=round((z-z0)/db0_prec)+1;
                    if db_count_0(x,y,z)
                        count=count+1;
                        mag=sub_list(o4,4:6);
                        mag0(1,1)=db_0(x,y,z,1);
                        mag0(1,2)=db_0(x,y,z,2);
                        mag0(1,3)=db_0(x,y,z,3);
                        mag=mag./norm(mag);
                        if ~norm(mag0)
                            pause
                        end
                        mag0=mag0./norm(mag0);
                        Error_DB(count,1)=acos(sum(mag.*mag0));
                    end
                end
            end
        end
    end
    fprintf('DataBase average error: %f\n',rad2deg(mean(Error_DB)))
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
beep