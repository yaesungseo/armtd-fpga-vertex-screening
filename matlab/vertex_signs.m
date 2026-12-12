function S = vertex_signs(K,V)
% Only the parameter-cube VERTICES, whose coordinates are exactly +/-1.
assert(all(K(:)==0 | K(:)==1 | isnan(K(:))));
assert(all(abs(V(:))==1));
% Parity of selected negative coordinates replaces all monomial products.
S=1-2*mod(double(K==1)'*double(V<0),2);
end
