%% IMU数据预处理脚本，输入为手表数据all.csv，已经Oculus VR的数据oculus.csv
% 还差一个磁力计的初始态消除
format long
% Acc Gryo Mag Pos Ori Quat
pause_param=.2;
%% 是否除噪，很重要
DeNoiz=0;
%% 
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
    for o2=1:length(acc)-1
        if acc(o2,1)>=acc(o2+1,1)
            disp('Error: Time stamp not in increasing order')
            disp(strcat(sublist(1).folder,'\accelerometer.csv'))
            disp('Press Any Key to Continue or Press Ctrl+C and Debug')
            pause(1.5*pause_param)
        end
    end
%%     Gryoscope data read in
%     disp(strcat('Loading:',32,sublist(1).folder,'\gyroscope.csv'))
%     gyro=readtable(strcat(sublist(1).folder,'\gyroscope.csv'));
%     gyro=table2array(gyro(:,4:7));
    for o2=1:length(gyro)-1
        if gyro(o2,1)>=gyro(o2+1,1)
            disp('Error: Time stamp not in increasing order')
            disp(strcat(sublist(1).folder,'\gyroscope.csv'))
            disp('Press Any Key to Continue or Press Ctrl+C and Debug')
            pause(1.5*pause_param)
        end
    end
%%     Magnetometer data read in
%     disp(strcat('Loading:',32,sublist(1).folder,'\magnetometer.csv'))
%     mag=readtable(strcat(sublist(1).folder,'\magnetometer.csv'));
%     mag=table2array(mag(:,4:7));
    for o2=1:length(mag)-1
        if mag(o2,1)>=mag(o2+1,1)
            disp('Error: Time stamp not in increasing order')
            disp(strcat(sublist(1).folder,'\magnetometer.csv'))
            disp('Press Any Key to Continue or Press Ctrl+C and Debug')
            pause(1.5*pause_param)
        end
    end
%%     Oculus data read in
%     time_drift=textread(strcat(sublist(1).folder,'\sync.txt'),'%d');
    disp(strcat('Loading:',32,sublist(1).folder,'\oculus_data.csv'))
    oculus=table2array(readtable(strcat(sublist(1).folder,'\oculus_data.csv')));
    for o2=1:length(oculus)-1
        if oculus(o2,1)>=oculus(o2+1,1)
            disp('Error: Time stamp not in increasing order')
            disp(strcat(sublist(1).folder,'\oculus_data.csv'))
            disp(o2)
            disp('Press Any Key to Continue or Press Ctrl+C and Debug')
            pause(1.5*pause_param)
        end
    end
    oculus(:,1)=oculus(:,1)-oculus(1,1)+gyro(1,1);
%     Human Checking on Timeline---------------------------------------------------------------
    disp('Data Loaded------')
    pause(.5*pause_param)
    disp('Please check the data')
    plot(acc(:,1))
    title('Accelerometer Timeline')
    fprintf('Accelerometer Data Timeline Starting from  %d to %d\n',acc(1,1),acc(length(acc),1))
    pause(2*pause_param)
    plot(gyro(:,1)) 
    title('Gyroscope Timeline')
    fprintf('Gyroscope Data Timeline Starting from        %d to %d\n',gyro(1,1),gyro(length(gyro),1))
    pause(2*pause_param)
    plot(mag(:,1))
    title('Magnetometer Timeline')
    fprintf('Magnetometer Data Timeline Starting from %d to %d\n',mag(1,1),mag(length(mag),1))
    pause(2*pause_param)
    plot(oculus(:,1))
    title('Oculus Timeline')
    fprintf('Oculus Data Timeline Starting from              %d to %d\n',oculus(1,1),oculus(length(oculus),1))
    pause(2)
    pause(.5*pause_param)
    close
%% Time Synchronization------------------------------------------------------------------------
    disp('Synchronizing Timestamps Using Gyroscope Readings and Oculus Angular Movement Data.')
    disp('Check the Data.')
    disp('If you find anything wrong with the synchronized data, revise the Armtrack_Sync parameters.')
    Angular_Velocity_Normalized=[oculus(:,1),power(sum(power(oculus(:,19:21),2),2),.5)];
    Gyro_Normalized=[gyro(:,1),power(sum(power(gyro(:,2:4),2),2),.5)];
    sampling_dt=15;
    estimated_error_range=100000;
    initial_search_dt=250;
    time_drift=Armtrack_Sync(Gyro_Normalized,Angular_Velocity_Normalized,sampling_dt,estimated_error_range,initial_search_dt,2);
%     Oculus Data 
    oculus(:,9:15)='';
    oculus(:,1)=oculus(:,1)+time_drift;
    disp(size(oculus))
%     Linear Interpolation - Data Synchronization & Augmentation
    pause(1*pause_param)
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
    pause(2*pause_param)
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
            pause(2*pause_param)
        end
        if T1gyro>t || T2gyro<t
            disp('error')
            disp(i2)
            disp('gyro')
            pause(2*pause_param)
        end
        if T1mag>t || T2mag<t
            disp('error')
            disp(i3)
            disp('mag')
            pause(2*pause_param)
        end
        if T1oculus>t || T2oculus<t
            disp('error')
            disp(i4)
            disp('ocu')
            pause(2*pause_param)
        end
        data_acc=(acc(i1,2:4)*(T2acc-t)+acc(i1+1,2:4)*(t-T1acc))/(T2acc-T1acc);
        data_gyro=(gyro(i2,2:4)*(T2gyro-t)+gyro(i2+1,2:4)*(t-T1gyro))/(T2gyro-T1gyro);
        data_mag=(mag(i3,2:4)*(T2mag-t)+mag(i3+1,2:4)*(t-T1mag))/(T2mag-T1mag);
        data_oculus=(oculus(i4,2:14)*(T2oculus-t)+oculus(i4+1,2:14)*(t-T1oculus))/(T2oculus-T1oculus);
        X(i5,:)=[t-t1,data_acc,data_gyro,data_mag,data_oculus];
        if max(data_oculus)>100 || max(X(i5,[2:7,11:23]))>100
            disp(i5)
            disp(t)
            disp(max(data_oculus))
            disp(max(X(i5,[2:7,11:23])))
            disp((T2oculus-T1oculus))
            disp('^%$#@#$%^&%$##$%@^&')
            pause(2*pause_param)
        end
        if ~(i5-10000*floor(i5/10000))
            fprintf('Processing......%d\n',i5);
        end
    end
%     eval(strcat('data_',list(o1).name,'=X;'))
    X(floor(length(X)/batch_size)*batch_size+1:length(X),:)='';
    A=X;
    Output_File_Name=strcat(Output_File_Name,'_Ori_WV_Loc_WV');
    if DeNoiz
        Output_File_Name=strcat(Output_File_Name,'_Denoised');
    else
        Output_File_Name=strcat(Output_File_Name,'_Undenoised');
    end
    % disp(size(A))
    N=length(A);
    %% 旋转矩阵转置
    for o2=1:N
        A(o2,14:17)=rotm2quat(quat2rotm(A(o2,14:17)).');
    end
    %% Quaternion Transformation into 3-d Rotation Vector------------------------------------------
    At=A(:,14:23);
    for o2=1:N
        if A(o2,14)<0
            A(o2,14:17)=-1*A(o2,14:17);  
        end
        if sum(abs(A(o2,15:17)))
            A(o2,15:17)=( A(o2,15:17) /power(sum(power(A(o2,15:17),2),2),.5) ) *acos(A(o2,14))*2;
        end
    end
    disp(size(A))
    A(:,[14,18:23])='';
    % 还缺一个：要保证14,15,16，三维旋转向量
    disp(size(A))
    A=[A,At];
    disp(size(At))
    %% 将手柄位置信息转化为手表位置信息+手柄姿态转化手表姿态
    disp('将手柄姿态信息转化为手表姿态信息')
    disp('Ori_CV ---> Ori_WV')
    disp('将手柄位置信息转化为手表位置信息')
    disp('Loc_CV ---> Loc_WV')
    load R_Left_Ultimato.mat
    load Armtrack_Frame_Loc_Bias_Result.mat
%     plot(A(:,11:13))
    for o2=1:N
        ori=R_Left_mini*quat2rotm(A(o2,17:20));
        A(o2,17:20)=rotm2quat(ori);
        A(o2,11:13)=A(o2,11:13)+Bias_Vector_Watch_Controller*ori;
    end
%     figure
%     plot(A(:,11:13))
%     pause
    %% Denoise Acceleration Data----------------------------------------------------------------------
    if DeNoiz
        fprintf('Denoising Acceleration Data......\n')
        for o2=2:4
            fprintf('Processing...... (%d/3)\n',o2-1)
            t1=floor(N*7/10+rand*(N-2000)/5);
            t2=t1+1000;
            plot(A(t1:t2,1)/1000,A(t1:t2,o2),'g')
            hold on
            xlabel('Time(s)');
            A(:,o2)=Armtrack_Denoise(A(:,o2),50,[1,4,16,20,6,3],1,.35,2);
            plot(A(t1:t2,1)/1000,A(t1:t2,o2),'r')
            title(strcat('Acceleration Denoising',32,'(',num2str(o2-1),'/3)'));
            disp('Check the Denoising Result.')
            disp('Press ENTER to continue')
            pause()
            close
        end
        % Denoise Gryo Scope Data? ---------------------------------------------------------------------
        % for o1=5:7
        %     A(:,o1)=Armtrack_Denoise(A(:,o1),50,[1,4,16,20,6,3],1,.1,10);
        % end
        % Denoise Magnetometer Data-------------------------------------------------------------------
        fprintf('Denoising Magnetometer Data......\n')
        for o2=8:10
            fprintf('Processing...... (%d/3)\n',o2-7)
            t1=floor(N*7/10+rand*(N-2000)/5);
            t2=t1+1000;
            plot(A(t1:t2,1)/1000,A(t1:t2,o2),'g')
            hold on
            xlabel('Time(s)');
            A(:,o2)=Armtrack_Denoise(A(:,o2),35,[1,2,5,4,2,1],0.2,.4,1);
            plot(A(t1:t2,1)/1000,A(t1:t2,o2),'r')
            title(strcat('Magnetometer Denoising',32,'(',num2str(o2-7),'/3)'));
            disp('Check the Denoising Result.')
            disp('Press ENTER to continue')
            pause()
            close
        end
    end
    %% Saving Original Magnetometer Data-----------------------------------------------------------
    M=A(:,[1,8,9,10]);
    %% Delete Wrong Magnet
    Magnet_Error_Count=0;
    temp=0;
    M_Abs=power(sum(power(M(:,2:4),2),2),.5);
    for o2=1:N
        if M_Abs(o2)>100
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
            disp('Deleted')
        end
        if temp2==2
            disp('Ignored')
        end
    end
    Mean_Velocity=mean(power(sum(power(A(:,21:23),2),2),.5));
    disp('---------------------------------------------')
    %% Magnetometer Data Normalization------------------------------------------------------------
    A(:,8:10)=A(:,8:10)./power(sum(power(A(:,8:10),2),2),.5);
    %%     Saving A & M
    disp(strcat('Saving Data Processed Data as: Data_',Output_File_Name,'.mat'))
    save (strcat('Data_',Output_File_Name,'.mat'),'A','M','dt')
    % Data File Generation----------------------------------------------------------------------------
    Output_Dir='D:\Files\.Armtrack\data\data_ready_to_use\Ori_WV_Loc_WV\';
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
    Mean_Velocity=mean(power(sum(power(A(:,21:23),2),2),.5));
    M_Abs=power(sum(power(M(:,2:4),2),2),.5);
    Mean_Magnet_Intensity=mean(M_Abs);
    Magnet_Intensity_Variance=var(M_Abs);
    Magnet_Quality=Mean_Magnet_Intensity/power(Magnet_Intensity_Variance,.5);
    Magnet_Error_Count=0;
    for o2=1:N-7199
        if M_Abs(o2)>100
            Magnet_Error_Count=Magnet_Error_Count+1;
        end
    end
    disp('-----------------Summary------------------')
    fprintf('%s\n',list(o1).name)
    disp(size(A))
    disp('---------------------------------------------')
    fprintf('Mean_Velocity=%f\n',Mean_Velocity)
    disp('---------------------------------------------')
    fprintf('Mean_Magnet_Intensity=%f\n',Mean_Magnet_Intensity)
    fprintf('Magnet_Intensity_Variance=%f\n',Magnet_Intensity_Variance)
    fprintf('Magnet_Quality=%f\n',Magnet_Quality)
    disp('---------------------------------------------')
    fprintf('Magnet_Error_Count (>100ut) : %d\n',Magnet_Error_Count)
    disp('---------------------------------------------')
    disp('Press ENTER to Continue')
    pause(2.5*pause_param)
    fprintf('\n\nDone with %s\n\n\n',list(o1).name)
end

for o1=1:7
    disp('D O N E')
end
% disp(size(A))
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
for o1=1:3
    beep
    pause(.4)
end