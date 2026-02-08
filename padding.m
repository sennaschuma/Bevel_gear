% padding function
function s=padding(s,seg)
    if isempty(s)
        s=seg;
    elseif size(seg,1)>size(s,1)
        sa_pad=nan(size(seg,1)-size(s,1),size(s,2));
        sa=cat(1,s,sa_pad);
        s=cat(2,sa,seg);
    elseif size(seg,1)==size(s,1)
        s=cat(2,s,seg);
    else 
        sa_pad=nan(size(s,1)-size(seg,1),size(seg,2));
        sa=cat(1,seg,sa_pad);
        s=cat(2,s,sa);
    end
end