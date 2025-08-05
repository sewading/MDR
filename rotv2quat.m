function q=rotv2quat(vs)
    assert(size(vs,2)==3 || size(vs,1)==3)
    if size(vs,2)==3
        N=size(vs,1);
        q=zeros(N,4);
        for o1=1:N
            v=vs(o1,:);
            theta=norm(v);
            if theta
                axis=v./theta;
            else
                axis=[0,0,0];
            end
            q(o1,:)=[cos(theta/2),sin(theta/2).*axis];
        end
    else
        N=size(vs,2);
        q=zeros(4,N);
        for o1=1:N
            v=vs(:,o1);
            theta=norm(v);
            if theta
                axis=v./theta;
            else
                axis=[0;0;0];
            end
            q(:,o1)=[cos(theta/2);sin(theta/2).*axis];
        end
    end
end