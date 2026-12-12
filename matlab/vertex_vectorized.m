function margin = vertex_vectorized(A,b,K,V)
S=vertex_signs(K,V);
margin=max(A*S-b,[],1);
end
