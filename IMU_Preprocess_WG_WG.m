%% Armtrack_Preprocessing_Aligned_Reference_Frame_with_Multi_Calibration_with_Location_Bias_Erased
% 此版本的预处理脚步包含：
%   1. 姿态表示由 "VR坐标系下的Controller姿态" 转化为 "地理坐标系下的手表姿态"
%       即手表的xyz三轴在地理坐标系下的表示。需要加载 "R_Left_Ultimato.mat"，以获取左矩阵。
%   2. 可以多重静止区间共同决定 "VR坐标系下的Controller姿态" 到 "地理坐标系下的手表姿态" 的转化。
%   3. 将 "手柄所测得的自身位置" 转化为 "手表表盘中心位置"。
%       需加载"Armtrack_Frame_Loc_Bias_Result.mat" 以获取手柄中心到手表中心的矢量在手表坐标系下的表示。
% 20211124
%       现只需要以手表数据的 all.csv 作为输入即可
%%（对多重静止点采样）
format long
% Acc Gryo Mag Pos Ori Quat Velo Angu
%% 是否除噪，很重要
DeNoiz=0;
%% 一些设置
list=dir('D:\Files\.Armtrack\data\raw_data');
dt=20; % Sampling time step length
batch_size=1024;
fprintf('Sampling Frequency = %d Hz \n',1000/dt);

if length(list)<=2
    disp('No Data Found in ''D:\Files\.Armtrack\data\raw_data''')
end

for o1=3:length(list)
    clear A acc gyro mag oculus X;
    A=[];
    Output_File_Name='IMU_';
    Output_File_Name=strcat(Output_File_Name,list(o1).name);
    sublist=dir(strcat(list(o1).folder,'\',list(o1).name));
    % ------------------------------------------------++++++++++++++
    broken_time_line=000;
    % ------------------------------------------------++++++++++++++
    %% 读取 all.csv
    disp(strcat('Loading:',32,sublist(1).folder,'\all.csv'))
    ALL=readtable(strcat(sublist(1).folder,'\all.csv'));
    watch_data=table2array(ALL(:,4:7));
    % 根据第三列的sensor信息，分出不同sensor的数据
    %% 从 all.csv 中读取各sensor数据
    disp('Processing Watch Data ......')
    N=size(ALL,1);
    acc=zeros(floor(N/5.5),4);
    gyro=zeros(floor(N/5.5),4);
    mag=zeros(floor(N/5.5),4);
    acc_count=0;
    gyro_count=0;
    mag_count=0;
    for o2=1:N
        temp=cell2mat(table2cell(ALL(o2,3)));
        if temp(9)=='A'
            acc_count=acc_count+1;
            acc(acc_count,:)=watch_data(o2,:);
        else
            if temp(9)=='G'
                gyro_count=gyro_count+1;
                gyro(gyro_count,:)=watch_data(o2,:);
            else
                if temp(9)=='M'
                    mag_count=mag_count+1;
                    mag(mag_count,:)=watch_data(o2,:);
                end
            end
        end
        if ~mod(o2,10000)
            fprintf('Round %d / %d ......\n', o2, N)
        end
    end
    clear acc_count gyro_count mag_count watch_data
    if sum(diff(acc(:,1))<0)
        acc=sortrows(acc,1);
    end
    if sum(diff(gyro(:,1))<0)
        gyro=sortrows(gyro,1);
    end
    if sum(diff(mag(:,1))<0)
        mag=sortrows(mag,1);
    end
    %%     Accelerometer data read in
%     disp(strcat('Loading:',32,sublist(1).folder,'\accelerometer.csv'))
%     acc=readtable(strcat(sublist(1).folder,'\accelerometer.csv'));
%     acc=table2array(acc(:,4:7));
    if broken_time_line
        acc(1:broken_time_line,:)=[];
    end
    for o2=1:length(acc)-1
        if acc(o2,1)>=acc(o2+1,1)
            disp('Error: Time stamp not in increasing order')
            disp(strcat(sublist(1).folder,'\accelerometer.csv'))
            disp('Press Any Key to Continue or Press Ctrl+C and Debug')
            pause
        end
    end
    %%     Gryoscope data read in
%     disp(strcat('Loading:',32,sublist(1).folder,'\gyroscope.csv'))
%     gyro=readtable(strcat(sublist(1).folder,'\gyroscope.csv'));
%     gyro=table2array(gyro(:,4:7));
    if broken_time_line
        gyro(1:broken_time_line,:)=[];
    end
    for o2=1:length(gyro)-1
        if gyro(o2,1)>=gyro(o2+1,1)
            disp('Error: Time stamp not in increasing order')
            disp(strcat(sublist(1).folder,'\gyroscope.csv'))
            disp('Press Any Key to Continue or Press Ctrl+C and Debug')
            pause
        end
    end
    %%     Magnetometer data read in
%     disp(strcat('Loading:',32,sublist(1).folder,'\magnetometer.csv'))
%     mag=readtable(strcat(sublist(1).folder,'\magnetometer.csv'));
%     mag=table2array(mag(:,4:7));
    if broken_time_line
        mag(1:broken_time_line,:)=[];
    end
    for o2=1:length(mag)-1
        if mag(o2,1)>=mag(o2+1,1)
            disp('Error: Time stamp not in increasing order')
            disp(strcat(sublist(1).folder,'\magnetometer.csv'))
            disp('Press Any Key to Continue or Press Ctrl+C and Debug')
            pause
        end
    end
    %%     Oculus data read in
    %     time_drift=textread(strcat(sublist(1).folder,'\sync.txt'),'%d');
    disp(strcat('Loading:',32,sublist(1).folder,'\oculus_data.csv'))
    oculus=table2array(readtable(strcat(sublist(1).folder,'\oculus_data.csv')));
    if broken_time_line
        oculus(1:floor(broken_time_line*4/3),:)=[];
    end
    if ~issorted(oculus(:,1))
        disp('Oculus Data 存在乱序')
        oculus=sortrows(oculus,1);
    end
    for o2=1:length(oculus)-1
        if oculus(o2,1)>=oculus(o2+1,1)
            disp('Error: Time stamp not in increasing order')
            disp(strcat(sublist(1).folder,'\oculus_data.csv'))
            disp(o2)
            disp('Press Any Key to Continue or Press Ctrl+C and Debug')
            pause
        end
    end
    oculus(:,1)=oculus(:,1)-oculus(1,1)+gyro(1,1);
    %%     Human Checking on Timeline---------------------------------------------------------------
    disp('Data Loaded------')
    pause(.5)
    disp('Check the data')
    plot(acc(:,1))
    title('Accelerometer Timeline')
    fprintf('Accelerometer Data Timeline Starting from  %d to %d\n',acc(1,1),acc(length(acc),1))
    pause()
    plot(gyro(:,1)) 
    title('Gyroscope Timeline')
    fprintf('Gyroscope Data Timeline Starting from        %d to %d\n',gyro(1,1),gyro(length(gyro),1))
    pause()
    plot(mag(:,1))
    title('Magnetometer Timeline')
    fprintf('Magnetometer Data Timeline Starting from %d to %d\n',mag(1,1),mag(length(mag),1))
    pause()
    plot(oculus(:,1))
    title('Oculus Timeline')
    fprintf('Oculus Data Timeline Starting from              %d to %d\n',oculus(1,1),oculus(length(oculus),1))
    pause()
    pause(.5)
    close
%%     Time Synchronization------------------------------------------------------------------------
    disp('Synchronizing Timestamps Using Gyroscope Readings and Oculus Angular Movement Data.')
    disp('Check the Data.')
    disp('If you find anything wrong with the synchronized data, revise the Armtrack_Sync parameters.')
    Angular_Velocity_Normalized=[oculus(:,1),power(sum(power(oculus(:,19:21),2),2),.5)];
    Gyro_Normalized=[gyro(:,1),power(sum(power(gyro(:,2:4),2),2),.5)];
    sampling_dt=20;
    estimated_error_range=60000;
    max_clip_len=300000;
    initial_search_dt=240;
    LG=min(length(Gyro_Normalized),max_clip_len/20);
    LA=min(length(Angular_Velocity_Normalized),max_clip_len/15);
    time_drift=Armtrack_Sync(Gyro_Normalized(1:LG,:),Angular_Velocity_Normalized(1:LA,:),sampling_dt,estimated_error_range,initial_search_dt,-1);
%     Oculus Data 
    oculus(:,9:15)='';
    oculus(:,1)=oculus(:,1)+time_drift;
    disp(size(oculus))
%%    Linear Interpolation - Data Synchronization & Augmentation
    pause(1)
    clear X t
    t1=max([acc(1,1),gyro(1,1),mag(1,1),oculus(1,1)]);
    t2=min([acc(length(acc),1),gyro(length(gyro),1),mag(length(mag),1),oculus(length(oculus),1)]);
    plot([acc(1,1),acc(length(acc),1)],[2,2]);
    hold on
    plot([gyro(1,1),gyro(length(gyro),1)],[3,3]);
    hold on
    plot([mag(1,1),mag(length(mag),1)],[4,4]);
    hold on
    plot([oculus(1,1),oculus(length(oculus),1)],[5,5]);
    hold on
    plot([t1,t1,t2,t2],[6,1,1,6],'k')
    pause()
    close
    disp('Generating Dataset')
    i1=1; i2=1; i3=1; i4=1; i5=0;
    X=zeros(floor((t2-t1)/dt)+1,1 +3+3+3 +3 +4 +3 +3);
    for t=t1 : dt : t2-1
        i5=i5+1;
        while acc(i1+1,1)<t
            i1=i1+1;
        end
        while gyro(i2+1,1)<t
            i2=i2+1;
        end
        while mag(i3+1,1)<t
            i3=i3+1;
        end
        while oculus(i4+1,1)<t
            i4=i4+1;
        end
        T1acc=acc(i1,1); T2acc=acc(i1+1,1);
        T1gyro=gyro(i2,1); T2gyro=gyro(i2+1,1);
        T1mag=mag(i3,1); T2mag=mag(i3+1,1);
        T1oculus=oculus(i4,1); T2oculus=oculus(i4+1,1);
        if T1acc>t || T2acc<t
            disp('error')
            disp(i1)
            disp('acc')
            pause
        end
        if T1gyro>t || T2gyro<t
            disp('error')
            disp(i2)
            disp('gyro')
            pause
        end
        if T1mag>t || T2mag<t
            disp('error')
            disp(i3)
            disp('mag')
            pause
        end
        if T1oculus>t || T2oculus<t
            disp('error')
            disp(i4)
            disp('ocu')
            pause
        end
        data_acc=(acc(i1,2:4)*(T2acc-t)+acc(i1+1,2:4)*(t-T1acc))/(T2acc-T1acc);
        data_gyro=(gyro(i2,2:4)*(T2gyro-t)+gyro(i2+1,2:4)*(t-T1gyro))/(T2gyro-T1gyro);
        data_mag=(mag(i3,2:4)*(T2mag-t)+mag(i3+1,2:4)*(t-T1mag))/(T2mag-T1mag);
        data_oculus_part1=(oculus(i4,2:4)*(T2oculus-t)+oculus(i4+1,2:4)*(t-T1oculus))/(T2oculus-T1oculus);
        data_oculus_part2=rotv2quat((quat2rotv(oculus(i4,5:8))*(T2oculus-t)+quat2rotv(oculus(i4+1,5:8))*(t-T1oculus))/(T2oculus-T1oculus));
        data_oculus_part3=(oculus(i4,9:14)*(T2oculus-t)+oculus(i4+1,9:14)*(t-T1oculus))/(T2oculus-T1oculus);
        data_oculus=[data_oculus_part1,data_oculus_part2,data_oculus_part3];
        X(i5,:)=[t-t1,data_acc,data_gyro,data_mag,data_oculus];
        if max(data_oculus)>100 || max(X(i5,[2:7,11:23]))>100
            disp(i5)
            disp(t)
            disp(max(data_oculus))
            disp(max(X(i5,[2:7,11:23])))
            disp((T2oculus-T1oculus))
            disp('^%$#@#$%^&%$##$%@^&')
            pause
        end
        if ~(i5-10000*floor(i5/10000))
            fprintf('Processing......%d\n',i5);
        end
    end
%     eval(strcat('data_',list(o1).name,'=X;'))
    X(floor(length(X)/batch_size)*batch_size+1:length(X),:)='';
    A=X;
%     if DeNoiz
%         Output_File_Name=strcat(Output_File_Name,'_Denoised');
%     else
%         Output_File_Name=strcat(Output_File_Name,'_Undenoised');
%     end
    disp(size(A))
    N=length(A);
    %% Transfer Groundtruth from VR Reference into Geo Reference
    % from :
    %         Handle Orientation in VR Reference
    % into: 
    %         Watch Orientation in Geo Reference
    load R_Left_Ultimato.mat
    load Armtrack_Frame_Loc_Bias_Result.mat
    %% First of All, Find the Static Moments of the System
    Static_Threshold=20000; %判断开头是否静止所用的时间阈值，单位：毫秒
    N_clip=0;

    N_clips_max=1;    
    detection_range=min(20000,floor(N/2.5))
    while ~N_clip
        N_check=floor(Static_Threshold/dt);
        fprintf('Looking for Static Moments with Threshold as %dms\n',Static_Threshold)
        A_clip=[];
        is_static=ones(N,1);
        is_static(1)=0;
        static_start=[];
        static_end=[];
        for o2=2:detection_range
            if abs(norm(A(o2,2:4))-9.8)>0.5 %Check Gravity
                is_static(o2)=0;
    %             fprintf('Gravity NOT Static: [%f,%f,%f], Time: %f\n',A(o2,2),A(o2,3),A(o2,4),o2*dt)
            end
            if norm(A(o2,5:7))>0.1 %Check Angular Velocity
                is_static(o2)=0;
    %             fprintf('Gyroscope NOT Static: [%f,%f,%f], Time: %f\n',A(o2,5),A(o2,6),A(o2,7),o2*dt)
            end
            if norm(A(o2,8:10))>111 %Check Magnet
                is_static(o2)=0;
    %             fprintf('Magnet NOT Normal: [%f,%f,%f], Time: %f\n',A(o2,8),A(o2,9),A(o2,10),o2*dt)
            end
            if is_static(o2)==1 && is_static(o2-1)==0
                static_start=[static_start;o2];
            end
            if is_static(o2)==0 && is_static(o2-1)==1
                static_end=[static_end;o2];
            end
        end
        if length(static_start)~=length(static_end)
            assert(length(static_start)-length(static_end)==1)
            static_start(length(static_start))=[];
        end
        if length(static_start)==length(static_end)
            for o2=1:length(static_start)
                if N_clip<N_clips_max
                    if static_end(o2)-static_start(o2)>=N_check
                        t1=floor(static_start(o2)+(static_end(o2)-static_start(o2)-N_check)/2);
                        t2=floor(static_end(o2)-(static_end(o2)-static_start(o2)-N_check)/2);
                        clip=mean(A(t1:t2,:));
                        A_clip=[A_clip;clip];
                        N_clip=N_clip+1;
                    end
                end
            end
        end
        N_clip=size(A_clip,1);
        fprintf('Found %d Clips of Static Moments with Threshold as %dms\n',N_clip,Static_Threshold)
%     disp('Press Any Key to Proceed......')
        if ~N_clip
            Static_Threshold=Static_Threshold*.9-100;
        end
        if Static_Threshold<=0
            disp('----------------------------------------------------------------------------')
            fprintf('System is NEVER Static')
            disp('----------------------------------------------------------------------------')
            pause
        end
    end
    fprintf('Static Time: %d\n',A_clip(:,1)-A(1,1))
    pause(1)
    clear Geo_xyz_Watch Watch_xyz_Geo Watch_xyz_VR Handle_xyz_VR
    if N_clip
        %% If It Is Static During the First Several Seconds, Then We Try to Find the Right_Matrix
        for o2=1:N_clip
            Grav_Watch_Static=A_clip(o2,2:4);
            Mag_Watch_Static=-A_clip(o2,8:10);
            Mag_Watch_Static=Mag_Watch_Static./power(sum(power(Mag_Watch_Static,2),2),.5);
            Gravity_Intensity=power(sum(power(Grav_Watch_Static,2),2),.5);
            Grav_Watch_Static=Grav_Watch_Static./power(sum(power(Grav_Watch_Static,2),2),.5);
            x_init=Mag_Watch_Static-sum(Grav_Watch_Static.*Mag_Watch_Static,2).*Grav_Watch_Static;
            x_init=x_init./power(sum(power(x_init,2),2),.5); %x轴指地理坐标系在芯片坐标系下的矢量
            z_init=-Grav_Watch_Static;
            y_init=cross(z_init,x_init);
            Geo_xyz_Watch(:,:,o2)=[x_init;y_init;z_init]; %地理坐标系三个轴在芯片坐标系下的表示
            Watch_xyz_Geo(:,:,o2)=Geo_xyz_Watch(:,:,o2).'; %右右右右右右右乘于芯片坐标系下的任意矢量，便得到该矢量在地理坐标系的表示
            q=A_clip(o2,14:17);
            q=q./norm(q);
            Handle_xyz_VR(:,:,o2)=quat2rotm(quaternion(q)).'; 
            %VR给的旋转矩阵是"矩阵乘列向量用的"，和我们的"行向量乘矩阵"的矩阵是转置关系。
            Watch_xyz_VR(:,:,o2)=R_Left_mini*Handle_xyz_VR(:,:,o2);
        end
        %% Search for The Best Transformation from VR Reference to Geo Reference
        loss_mini=Inf;
        count=0;
        clear loss 
        for theta4 = 0    :   .01     :   359.999
            count=count+1;
            cosn4=cos(theta4*pi()/180);
            sine4=sin(theta4*pi()/180);
            R4=[cosn4,  -sine4,   0;
                    sine4,   cosn4,   0;
                     0,         0,          1];
            R_Right=[0,  1,  0;
                            0,  0,  1;
                            1,  0,  0] * R4;
            loss(count)=0;
            for o2=1:N_clip
                Watch_xyz_Geo_guess=Watch_xyz_VR(:,:,o2)*R_Right;
                loss(count)=loss(count)+power(sum(sum(power(Watch_xyz_Geo_guess-Watch_xyz_Geo(:,:,o2),2)))/3,.5);
%                 loss(count)=loss(count)+rad2deg(dist(quaternion(rotm2quat(Watch_xyz_Geo_guess)),quaternion(rotm2quat(Watch_xyz_Geo(:,:,o2)))));
            end
            loss(count)=loss(count)/N_clip;
            if loss(count)<loss_mini
                loss_mini=loss(count);
                R_Right_mini=R_Right;
                Theta_Geo_VR=theta4;
            end
        end
        fprintf('Loss=%f\n',loss_mini)
        fprintf('θ=%f\n',Theta_Geo_VR)
        format 
        R_Right_mini
        format long
        fprintf('Angle Between Gravity & Magnet=%f\n',acos(sum(Grav_Watch_Static.*Mag_Watch_Static,2))*180/pi())
        plot(loss)
        disp('Press ENTER to Continue ......')
        pause
        close
    end
    %% Apply the R_Left & R_Right to All VR Orientation 
    % Apply the R_Right to All VR Location
    %   顺便将手柄中心位置数据转化为手表中心位置数据
    Original=A(:,11:17);
    disp('----------------------------------------------------------------------------')
    disp('Applying the R_Left & R_Right to All VR Orientation')
    disp('顺便将手柄中心位置数据转化为手表中心位置数据')
    A(:,11:13)=A(:,11:13)*R_Right_mini;
    for o2=1:N
        q=quaternion(A(o2,14:17));
        Handle_xyz_VR=quat2rotm(q).';
        Watch_xyz_Geo=R_Left_mini*Handle_xyz_VR*R_Right_mini;
        A(o2,14:17)=rotm2quat(Watch_xyz_Geo);
        % 手柄位置转化手表位置
        A(o2,11:13)=A(o2,11:13)+Bias_Vector_Watch_Controller*Watch_xyz_Geo;
        if ~mod(o2,10000)
            fprintf('Processing......%d\n',o2);
        end
    end
    disp('----------------------------------------------------------------------------')
    disp(size(A))
    %% Quaternion Transformation into 3-d Rotation Vector------------------------------------------
    At=A(:,14:23);
    for o2=1:N
        if A(o2,14)<0
            A(o2,14:17)=-1*A(o2,14:17);
            disp('四元数的cos(θ)有小于零的情况')
            pause
        end
        if sum(abs(A(o2,15:17)))
            A(o2,15:17)=(A(o2,15:17)/power(sum(power(A(o2,15:17),2),2),.5))*acos(A(o2,14))*2;
        end
        if ~mod(o2,10000)
            fprintf('Processing......%d\n',o2);
        end
    end
    disp(size(A))
    A(:,[14,18:23])='';
    % 还缺一个：要保证14,15,16，三维旋转向量
    disp(size(A))
    A=[A,At];
    disp(size(At))
    disp(size(A))
    %% Attention计算
%     clear D_G D_M A_G A_M _As 
%     DT=floor(200/dt); % 计算角速度用的时间差分
%     D_G=A(:,2:4)./power(sum(power(A(:,2:4),2),2),.5);
%     D_M=A(:,8:10)./power(sum(power(A(:,8:10),2),2),.5);
%     As=-A(:,5:7);
%     A_G=zeros(N,3);
%     A_M=zeros(N,3);
%     for o2=1+DT:N-DT
%         a_g=cross(D_G(o2-DT,:),D_G(o2+DT,:));
%         temp=norm(a_g);
%         if temp
%             a_g=asin(temp)*a_g/temp;
%             a_g=a_g./(DT*dt*2/1000);
%         else
%             a_g=[0,0,0];
%         end
%         A_G(o2,:)=a_g;
% 
%         a_m=cross(D_M(o2-DT,:),D_M(o2+DT,:));
%         temp=norm(a_m);
%         if temp
%             a_m=asin(temp)*a_m/temp;
%             a_m=a_m./(DT*dt*2/1000);
%         else
%             a_m=[0,0,0];
%         end
%         A_M(o2,:)=a_m;
%         if ~mod(o2,10000)
%             fprintf('Processing Attention......%d/%d\n',o2,N)
%         end
%     end
%     for o2=[1:DT,N-DT+1:N]
%         A_G(o2,:)=0;
%         A_M(o2,:)=0;
%     end
%     Loss_G=power(sum(power(A_G-As+sum(As.*D_G,2).*D_G,2),2),.5);  %重力计方向角速度误差，单位：rad/s
%     Loss_M=power(sum(power(A_M-As+sum(As.*D_M,2).*D_M,2),2),.5);  %磁力计方向角速度误差，单位：rad/s
%     A=[A,Loss_G,Loss_M];
%     disp(size(A))
    %% Gravity Direction Error & Magnet Direction Error（作为Attention的Groundtruth）
    clear Mag_Geo Grav_Geo
    N=length(A);
    Grav_Geo=zeros(N,3);
    Mag_Geo=zeros(N,3);
    for o2=1:N
        Mag_Watch=A(o2,8:10);
        Grav_Watch=A(o2,2:4);
        Mag_Watch=Mag_Watch./norm(Mag_Watch);
        Grav_Watch=Grav_Watch./norm(Grav_Watch);
        Watch_Geo=quat2rotm(quaternion(A(o2,17:20)));
        Mag_Geo(o2,:)=Mag_Watch*Watch_Geo;
        Grav_Geo(o2,:)=Grav_Watch*Watch_Geo;
        if ~mod(o2,10000)
            fprintf('Calculate Direction Error %d/%d\n',o2,N)
        end
    end
    Mag_Mean=mean(Mag_Geo);
    Mag_Mean=Mag_Mean./norm(Mag_Mean);
    Grav_Mean=mean(Grav_Geo);
    Error_Mag=acos(sum(Mag_Geo.*Mag_Mean,2))*180/pi();
    Error_Grav=acos(sum(Grav_Geo.*[0,0,-1],2))*180/pi();
    
    A=[A,Error_Grav,Error_Mag];
    disp(size(A))
    %% 重力角度和磁力角度的打分 & Weight for Attention
%     Grade_Mag=smooth(sigmoid(4-16*(Error_Mag/180)));
%     Grade_Grav=smooth(sigmoid(4-16*(Error_Grav/180)));
    Grade_Mag=(Error_Mag<=30);
    Grade_Grav=(Error_Grav<=30);
    w1=Grade_Mag.*Grade_Grav;
    w2=(1-Grade_Mag).*Grade_Grav;
    w3=Grade_Mag.*(1-Grade_Grav);
    w4=(1-Grade_Mag).*(1-Grade_Grav);
    A=[A,w1,w2,w3,w4];
    disp(size(A))
    %%
    Output_File_Name=strcat(Output_File_Name,'_Ori_WG_Loc_WG');
    %% 磁力就不归一化了，AND Magnetometer Readings Are All in Its Opposite Direction---------------------------------
    A(:,8:10)=-A(:,8:10);
%     ./power(sum(power(A(:,8:10),2),2),.5);
    %% Delete Wrong Magnet
    Magnet_Error_Count=0;
    temp=0;
    M_Abs=power(sum(power(A(:,8:10),2),2),.5);
    for o2=1:N
        if M_Abs(o2)>111
            Magnet_Error_Count=Magnet_Error_Count+1;
            temp=o2;
        end
    end
    if temp
        fprintf('Magnet_Error_Count=%d\n',Magnet_Error_Count)
        fprintf('We are going to delete timestep 1~%d, whose Magnet data is wrong\n',temp)
        exit=0;
        while ~exit
            temp2=input('Input "1" to Proceed, or "2" to Ignore: ');
            if isempty(temp2)
                disp('Invalid Input')
            else
                if temp2~=1 && temp2~=2
                    disp('Invalid Input')
                else
                    exit=1;
                end
            end
        end
        if temp2==1
            A(1:temp,:)=[];
            Error_Mag(1:temp,:)=[];
            Error_Grav(1:temp,:)=[];
            disp('Deleted')
        end
        if temp2==2
            disp('Ignored')
        end
    end
    Mean_Velocity=mean(power(sum(power(A(:,21:23),2),2),.5));
    disp('---------------------------------------------')
    %% Saving Data
    disp(strcat('Saving Data Processed Data as: Data_',Output_File_Name,'.mat'))
    save (strcat('Data_',Output_File_Name,'.mat'),'A','dt','Error_Mag','Error_Grav','Mean_Velocity','Theta_Geo_VR')
    % Data File Generation----------------------------------------------------------------------------
    Output_Dir='D:\Files\.Armtrack\data\data_ready_to_use\Ori_WG_Loc_WG\';
    % Output_File_Name=strcat('data_',datestr(now,30));
    if exist(strcat(Output_Dir,Output_File_Name,'.xlsx'))
        delete(strcat(Output_Dir,Output_File_Name,'.xlsx'))
    end
    if exist(strcat(Output_Dir,Output_File_Name,'.csv'))
        delete(strcat(Output_Dir,Output_File_Name,'.csv'))
    end
    fprintf('Writing %s%s.csv\n',Output_Dir,Output_File_Name)
    writematrix(A,strcat(Output_Dir,Output_File_Name,'.csv'))
    % fprintf('Writing %s%s.xlsx\n',Output_Dir,Output_File_Name)
    % writematrix(A,strcat(Output_Dir,Output_File_Name,'.xlsx'));
    %% Analysing
%     Mean_Velocity=mean(power(sum(power(A(:,21:23),2),2),.5));
    Mean_Magnet_Intensity=mean(M_Abs);
    Magnet_Intensity_Variance=var(M_Abs);
    Magnet_Quality=Mean_Magnet_Intensity/power(Magnet_Intensity_Variance,.5);
    disp('-----------------Summary------------------')
    fprintf('%s\n',list(o1).name)
    disp(size(A))
    disp('---------------------------------------------')
    fprintf('Angle Between Geo & VR=%f°\n',Theta_Geo_VR)
    fprintf('Angle Between Gravity & Magnet=%f°\n',acos(sum(Grav_Watch_Static.*Mag_Watch_Static,2))*180/pi())
    fprintf('Reference Frame Loss=%f\n',loss_mini)
    disp('---------------------------------------------')
    fprintf('Mean_Velocity=%f\n',Mean_Velocity)
    disp('---------------------------------------------')
    disp('                         Magnet')
    fprintf('Mean_Magnet_Intensity=%f μT\n',Mean_Magnet_Intensity)
    fprintf('Magnet_Intensity_Variance=%f μT\n',Magnet_Intensity_Variance)
%     fprintf('Magnet_Quality=%f\n',Magnet_Quality)
%     fprintf('Average_Magnet_Angular_Velocity_Error=%f rad/s\n',mean(Loss_M))
    fprintf('Average_Magnet_Direction_Error=%f°\n',mean(Error_Mag))
    fprintf('Average_Magnet_Grading=%f\n',mean(Grade_Mag))
    disp('---------------------------------------------')
    disp('                         Gravity')
%     fprintf('Average_Gravity_Angular_Velocity_Error=%frad/s\n',mean(Loss_G))
    fprintf('Average_Gravity_Direction_Error=%f°\n',mean(Error_Grav))
    fprintf('Average_Gravity_Grading=%f\n',mean(Grade_Grav))
    disp('---------------------------------------------')
    fprintf('Magnet_Error_Count (>100ut) : %d\n',Magnet_Error_Count)
    disp('If Exist, Already Deleted')
    disp('---------------------------------------------')
    disp('Press ENTER to Continue')
    pause
    fprintf('\n\nDone with %s\n\n\n',list(o1).name)
end

for o1=1:7
    disp('D O N E')
end
disp(size(A))
disp('Columns of the Dataset:')
disp('1: Timestamp')
disp('2-4: Accelerometer')
disp('5-7: Gyroscope')
disp('8-10: Magnetometer Normalized')
disp('11-13: Position Groundtruth')
disp('14-16: Orientation Groundtruth in the Form of Rotation Vector')
disp('17-20: Orientation Groundtruth in the Form of Quaternion')
disp('21-23: Velocity Measured via Oculus VR')
disp('24-26: Angular Velocity Measured via Oculus VR')
