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
    broken_time_line=0000;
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
    close
%%    Linear Interpolation - Data Synchronization & Augmentation
    pause(1)
    clear X t
    t1=max([acc(1,1),gyro(1,1),mag(1,1)]);
    t2=min([acc(length(acc),1),gyro(length(gyro),1),mag(length(mag),1)]);
    plot([acc(1,1),acc(length(acc),1)],[2,2]);
    hold on
    plot([gyro(1,1),gyro(length(gyro),1)],[3,3]);
    hold on
    plot([mag(1,1),mag(length(mag),1)],[4,4]);
    hold on
    plot([t1,t1,t2,t2],[6,1,1,6],'k')
    pause()
    close
    disp('Generating Dataset')
    i1=1; i2=1; i3=1; i4=1; i5=0;
    X=zeros(floor((t2-t1)/dt)+1,1 +3+3+3);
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
        T1acc=acc(i1,1); T2acc=acc(i1+1,1);
        T1gyro=gyro(i2,1); T2gyro=gyro(i2+1,1);
        T1mag=mag(i3,1); T2mag=mag(i3+1,1);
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
        data_acc=(acc(i1,2:4)*(T2acc-t)+acc(i1+1,2:4)*(t-T1acc))/(T2acc-T1acc);
        data_gyro=(gyro(i2,2:4)*(T2gyro-t)+gyro(i2+1,2:4)*(t-T1gyro))/(T2gyro-T1gyro);
        data_mag=(mag(i3,2:4)*(T2mag-t)+mag(i3+1,2:4)*(t-T1mag))/(T2mag-T1mag);
        X(i5,:)=[t-t1,data_acc,data_gyro,data_mag];
        if ~(i5-10000*floor(i5/10000))
            fprintf('Processing......%d\n',i5);
        end
    end
%     eval(strcat('data_',list(o1).name,'=X;'))
    X(floor(length(X)/batch_size)*batch_size+1:length(X),:)='';
    A=X;

    disp(size(A))
    N=length(A);
    M=A(:,8:10);
    A(:,8:10)=A(:,8:10)./power(sum(power(A(:,8:10),2),2),.5);
    %% Saving Data
    disp(strcat('Saving Data Processed Data as: Data_',Output_File_Name,'.mat'))
    save (strcat('Data_',Output_File_Name,'.mat'),'A', 'M', 'dt')
    % Data File Generation----------------------------------------------------------------------------
    Output_Dir='D:\Files\.Armtrack\data\data_ready_to_use\Watch_Only\';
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
end
