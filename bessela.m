% approximation of bessel function to save time
function q=bessela(M)
x_small_cutoff=0.2;
x_large_cutoff=5;
q=zeros(size(M));

for i=1:length(M)
    if double(M(i))<x_small_cutoff
        q(i)=-log(M(i)/2)-0.57721+M(i).^2/4-M(i)^4/64;
    elseif double(M(i))>x_large_cutoff
        q(i)=sqrt(pi/2*M(i).^-1)*exp(1+1/8./M(i)+9/128*M(i).^-2);
    else
        q(i)=-log(M(i)/2)-0.57721+M(i).^2/4-M(i)^4/64;
    end
end

end