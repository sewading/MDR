function v=quat2rotv(qs)
    assert(size(qs,2)==4 || size(qs,1)==4)
    if size(qs,2)==4
        N=size(qs,1);
        v=zeros(N,3);
        for o1=1:N
            q=qs(o1,:);
            if q(1)<0
                q=-q;
            end
            theta=2*acos(q(1));
            axis=q(2:4);
            axis=axis./norm(axis);
            v(o1,:)=axis*theta;
        end
    else
        N=size(qs,2);
        v=zeros(3,N);
        for o1=1:N
            q=qs(:,o1);
            if q(1)<0
                q=-q;
            end
            theta=2*acos(q(1));
            axis=q(2:4);
            axis=axis./norm(axis);
            v(:,o1)=axis*theta;
        end
    end
end