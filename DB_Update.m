function [db, merged ,dp_count]=DB_Update(ruler,x,y,z,mag,db,dp_count,R_merge)
    assert(length(ruler)==10)
    x0=ruler(1);    y0=ruler(2);    z0=ruler(3);    x1=ruler(4);    y1=ruler(5);
    z1=ruler(6);    nx=ruler(7);    ny=ruler(8);    nz=ruler(9);    db_index_prec=ruler(10);
    %% 此乃interpolation版本的db，使用点列表存储db，而非xyz的voxel
    %% 根据位置xyz，以及磁力矢量mag，存储datapoint
    x=max(x0,x); x=min(x1,x); ox=round((x-x0)/db_index_prec)+1;
    y=max(y0,y); y=min(y1,y); oy=round((y-y0)/db_index_prec)+1;
    z=max(z0,z); z=min(z1,z); oz=round((z-z0)/db_index_prec)+1;
%     count=0;
    mag=mag./norm(mag);
    merge_list=mag;
    for dx=[-1,0,1]
        for dy=[-1,0,1]
            for dz=[-1,0,1]
                if ox+dx>0 && ox+dx<=nx
                    if oy+dy>0 && oy+dy<=ny
                        if oz+dz>0 && oz+dz<=nz
%                             count=count+1;
                            sub_list=db{ox+dx, oy+dy, oz+dz};
                            kill_list=[];
                            for o1=1:size(sub_list,1)
                                datapoint_loc=sub_list(o1,1:3);
                                datapoint_mag=sub_list(o1,4:6);
                                distance=norm(datapoint_loc-[x,y,z]);
                                if distance<R_merge
                                    kill_list=[kill_list,o1];
                                    merge_ratio=(1-distance/R_merge)*0.6+0.3;
                                    merge_list=[merge_list;datapoint_mag*merge_ratio];
                                end
                            end
                            % 删除半径内的其他datapoint
                            if ~isempty(kill_list)
                                sub_list(kill_list,:)=[];
                                db{ox+dx,oy+dy,oz+dz}=sub_list;
                                dp_count=dp_count-size(kill_list,2);
                            end
                        end
                    end
                end
            end
        end
    end
%     count
    sub_list=db{ox,oy,oz};
    new_datapoint_mag=sum(merge_list,1);
    sub_list=[sub_list;x,y,z,new_datapoint_mag];
    db{ox,oy,oz}=sub_list;
    merged=size(merge_list,1)-1;
    dp_count=dp_count+1;
end