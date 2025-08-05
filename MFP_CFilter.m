% Complementary Filter 模块
function ori=MFP_CFilter(ori0, G_Watch, Angu_Watch, M_Watch, M_Geo_Anchor, Enable_Gravity, Enable_Magnet, k_G, k_M, k_A, dt)
    % ori0：上一帧的姿态，旋转矩阵
    % G_Watch：手表加速度计测得的总加速度
    G_Watch=G_Watch./norm(G_Watch);
    % Angu_Watch：手表陀螺仪测得的角速度
    M_Watch=M_Watch./norm(M_Watch);
    % M_Watch： 手表磁力计测得的磁力方向
    ori=ori0;
    %% 陀螺仪积分
    Angu_Geo=Angu_Watch*ori; %该角速度转换到地理坐标系下的表示
    Angle_Geo=Angu_Geo*dt/1000; %根据角速度得出的本次旋转矢量，地理坐标系
    theta=norm(Angle_Geo); %需要旋转的角度
    if theta
        axe=Angle_Geo./theta; %旋转轴 
        R=Rotation_By_Axis(-theta*k_A,axe);
        ori=ori*R; %在地理参考系下旋转手表的坐标系，左乘
    end
    %% 用磁力计校准陀螺仪的drift：
%     ori_before_mag=ori;
    if Enable_Magnet
        M_Geo_guess=M_Watch*ori;
        temp=cross(M_Geo_guess,M_Geo_Anchor); %叉乘，估计的磁力方向到"正确"的磁力方向的偏差
        theta=norm(temp);
        if theta
            axe=temp./theta; %转轴
            theta=asin(theta); %转角
            R=Rotation_By_Axis(-theta*k_M,axe);
            ori=ori*R;
        end
    end
%     ori_after_mag=ori;
    %% 检测重力是否可用：
    if Enable_Gravity 
        G_Geo_guess=G_Watch*ori;
        temp=cross(G_Geo_guess,[0,0,-1]); %叉乘，估计的磁力方向到"正确"的磁力方向的偏差
        theta=norm(temp);
        if theta
            axe=temp./theta; %转轴
            theta=asin(theta); %转角
            R=Rotation_By_Axis(-theta*k_G,axe);
            ori=ori*R;
        end
%         fprintf('G',o1,norm(A(o1,2:4)))
    end
end