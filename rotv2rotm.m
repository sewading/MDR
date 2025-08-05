function m=rotv2rotm(v)
    m=quat2rotm(rotv2quat(v));
end