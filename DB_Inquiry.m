function [M_Geo_DB, used]=DB_Inquiry(ruler,x,y,z,db,R_infer, N_infer)
    %% 此乃interpolation版本的db，使用点列表存储db，而非xyz的voxel
    assert(length(ruler)==10)
    x0=ruler(1);    y0=ruler(2);    z0=ruler(3);    x1=ruler(4);    y1=ruler(5);
    z1=ruler(6);    nx=ruler(7);    ny=ruler(8);    nz=ruler(9);    db_index_prec=ruler(10);
    %% 此乃interpolation版本的db，使用点列表存储db，而非xyz的voxel
    x=max(x0,x); x=min(x1,x); ox=round((x-x0)/db_index_prec)+1;
    y=max(y0,y); y=min(y1,y); oy=round((y-y0)/db_index_prec)+1;
    z=max(z0,z); z=min(z1,z); oz=round((z-z0)/db_index_prec)+1;
    %% 查询DB中是否可以给出xyz处的信息
    infer_list=[];
    for dx=[-1,0,1]
        for dy=[-1,0,1]
            for dz=[-1,0,1]
                if ox+dx>0 && ox+dx<=nx
                    if oy+dy>0 && oy+dy<=ny
                        if oz+dz>0 && oz+dz<=nz
                            sub_list=db{ox+dx, oy+dy, oz+dz};
                            for o1=1: size(sub_list,1)
                                datapoint_loc=sub_list(o1,1:3);
                                datapoint_mag=sub_list(o1,4:6);
                                distance=norm(datapoint_loc-[x,y,z]);
                                if distance<R_infer
                                    infer_ratio=1-(distance/R_infer)*0.6+0.3;
                                    infer_list=[infer_list ; datapoint_mag*infer_ratio];% , distance
                                end
                            end
                        end
                    end
                end
            end
        end
    end
    if size(infer_list,1)>=N_infer
%         infer_list
%         if size(infer_list,1)>N_infer && 0
%             infer_list=sortrows(infer_list, 4);
%         end
        M_Geo_DB=sum(infer_list(1:N_infer,1:3),1);
        used=1;
    else
        M_Geo_DB=0;
        used=0;
    end
end