function margin = vertex_cached(A,b,S)
margin=max(A*S-b,[],1);
end
