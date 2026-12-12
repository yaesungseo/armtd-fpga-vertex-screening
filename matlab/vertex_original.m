function margin = vertex_original(A,b,K,V)
% Original rotatotope.generate_constraints vertex loop, preserving arithmetic.
margin=zeros(1,size(V,2));
for i=1:size(V,2)
    lambdas=double(K).*V(:,i);
    lambdas(K==0 | isnan(K))=1;
    lambdas=prod(lambdas,1)';
    margin(i)=max(A*lambdas-b);
end
end
