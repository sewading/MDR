%% MDR_db3 调参
format long
clear
data_list={
%     'Data_IMU_chel0513_confer_test1_Undenoised_Ori_WG_Loc_WG.mat'
%     'Data_IMU_chel0513_hw_test1_Undenoised_Ori_WG_Loc_WG.mat'
    'Data_IMU_kang0215_test1_Undenoised_Ori_WG_Loc_WG.mat'
    'Data_IMU_kang0216_hw_test1_Undenoised_Ori_WG_Loc_WG.mat'
%     'Data_IMU_miaomiao0215_test1_Undenoised_Ori_WG_Loc_WG.mat'
%     'Data_IMU_miaomiao0218hw_test1_Undenoised_Ori_WG_Loc_WG.mat'
%     'Data_IMU_yuning0215_test1_Undenoised_Ori_WG_Loc_WG.mat'
%     'Data_IMU_yuning0218hw_test1_Undenoised_Ori_WG_Loc_WG.mat'
};
x_list= .91  :  .02  :  .99 ;
N_param_list=length(x_list);
N_list=length(data_list);
result=cell(3,N_param_list+1);
result{1,1}='avx2'; result{2,1}='Error_DB'; result{3,1}='Ori_Error'; 
for O1=1:N_param_list
    culmativeRatio=x_list(O1);
    result{1,O1+1}=culmativeRatio;    result{2,O1+1}=0;    result{3,O1+1}=0;
    for O2=1:N_list
        name=data_list{O2,1};
        load (name)
        MDR_db3
        result{2,O1+1}=result{2,O1+1}+mean(Error_DB);
        result{3,O1+1}=result{3,O1+1}+mean(Ori_Error);
        progress=(O1+O2/N_list-1)/N_param_list;
        disp('========================')
        culmativeRatio
        fprintf('总进程：%3.0f%%\n', progress*100)
        disp('========================')
        pause(1)
    end
    result{2,O1+1}=result{2,O1+1}/N_list;
    result{3,O1+1}=result{3,O1+1}/N_list;
end
writecell(result,strcat('D:\MDR_db3_culmativeRatio_II.csv'))
result
while 1
    pause(.5)
    beep
end