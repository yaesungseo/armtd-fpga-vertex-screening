function run_frozen_cpu_benchmark(fixturefile,outdir)
% Isolated frozen-input kernel benchmark. No planner/toolbox dependencies.
if ~exist(outdir,'dir'), mkdir(outdir); end
f=jsondecode(fileread(fixturefile)); N=numel(f); data=cell(1,N);
for i=1:N
 n=f(i).joints; masks=double(f(i).masks(:)'); D=numel(masks);
 K=zeros(n,D); V=zeros(n,2^n);
 for k=1:n
  K(k,:)=bitget(uint32(masks),k);
  V(k,:)=1-2*double(bitget(uint32(0:2^n-1),k));
 end
 data{i}=struct('A',reshape(f(i).A,[],D),'b',f(i).b(:),'K',K,'V',V,'S',vertex_signs(K,V));
end
% First-observed suites exclude process startup, JSON loading and reconstruction.
% These are NOT independent cold-start measurements.
first=zeros(1,3);
for m=1:3, t=tic; bench(data,m,1); first(m)=toc(t); end
maxerr=zeros(1,3); vertex_changes=zeros(1,2); group_changes=zeros(1,2);
retained=0; totalvertices=0; shape=zeros(N,5); cachebytes=0;
for i=1:N
 d=data{i}; a=vertex_original(d.A,d.b,d.K,d.V); b=vertex_vectorized(d.A,d.b,d.K,d.V); c=vertex_cached(d.A,d.b,d.S);
 maxerr=max(maxerr,[max(abs(a-b)),max(abs(a-c)),max(abs(a-f(i).margins(:)'))]);
 vertex_changes=vertex_changes+[nnz((a<=0)~=(b<=0)),nnz((a<=0)~=(c<=0))];
 group_changes=group_changes+[any(a<=0)~=any(b<=0),any(a<=0)~=any(c<=0)];
 assert(any(a<=0)==f(i).keep);retained=retained+any(a<=0);totalvertices=totalvertices+numel(a);
 shape(i,:)=[size(d.A,1),size(d.A,2),f(i).joints,numel(a),any(a<=0)];
 cachebytes=cachebytes+8*numel(d.S);
end
assert(all(maxerr<1e-12) && ~any(vertex_changes) && ~any(group_changes));
for w=1:3,for m=1:4,bench(data,m,1);end,end
% >=0.15 seconds per original batch, bounded to avoid runaway calibration.
t=tic;bench(data,1,1);cal=toc(t);reps=max(3,min(100,ceil(.15/cal)));
T=zeros(30,4);checks=zeros(30,4);orders=zeros(30,4);
for trial=1:30
 order=circshift(1:4,[0,mod(trial-1,4)]);orders(trial,:)=order;
 for m=order
  t=tic;checks(trial,m)=bench(data,m,reps);T(trial,m)=toc(t)/reps;
 end
end
assert(max(max(abs(checks(:,1:3)-checks(1,1))))<1e-8);
% Per-fixture warm medians: 6 rotated trials x 20 repeated calls.
P=zeros(N,3); perraw=zeros(N,6,3);
for i=1:N
 for trial=1:6
  for m=circshift(1:3,[0,mod(trial-1,3)])
   t=tic;bench(data(i),m,20);perraw(i,trial,m)=toc(t)/20;
  end
 end
 P(i,:)=reshape(median(perraw(i,:,:),2),1,3);
end
r=struct('date_local',char(datetime('now','TimeZone','America/New_York')), ...
 'matlab',version,'computer',computer,'fixture_count',N,'retained',retained,'discarded',N-retained, ...
 'total_vertices',totalvertices,'fixture_source',fixturefile,'labels',{{f.label}}, ...
 'methods',{{'original_loop','vectorized_including_signs','cached_signs','sign_preparation_only'}}, ...
 'first_observed_seconds_per_suite',first,'max_double_errors',maxerr, ...
 'vertex_decision_changes',vertex_changes,'group_decision_changes',group_changes, ...
 'repeats_per_trial',reps,'trials_seconds_per_suite',T,'trial_method_order',orders, ...
 'median_seconds_per_suite',median(T,1),'minimum_seconds_per_suite',min(T,[],1), ...
 'maximum_seconds_per_suite',max(T,[],1),'p95_seconds_per_suite',quantile(T,.95,1), ...
 'cached_sign_matrix_payload_bytes',cachebytes,'shape_rows_terms_joints_vertices_keep',shape, ...
 'per_fixture_median_seconds',P,'per_fixture_trials_seconds',perraw, ...
 'scope','Frozen real-data screening kernel only; excludes loading, input reconstruction, constraints/FRS generation, optimizer, transfers and FPGA execution. Cached method excludes sign creation; preparation measured separately. Includes common dispatch/checksum overhead. Warm repeated timings are not independent scene samples.');
id=fopen(fullfile(outdir,'cpu_benchmark.json'),'w');fprintf(id,'%s\n',jsonencode(r,PrettyPrint=true));fclose(id);
save(fullfile(outdir,'cpu_benchmark.mat'),'r');
fprintf('CPU_BENCHMARK_PASS fixtures=%d retained=%d max_errors=%s medians_ms=%s\n',N,retained,mat2str(maxerr),mat2str(1000*median(T,1)));
end
function checksum=bench(data,method,reps)
checksum=0;
for repeat=1:reps
 for i=1:numel(data)
  d=data{i};
  switch method
   case 1,v=vertex_original(d.A,d.b,d.K,d.V);
   case 2,v=vertex_vectorized(d.A,d.b,d.K,d.V);
   case 3,v=vertex_cached(d.A,d.b,d.S);
   case 4,v=vertex_signs(d.K,d.V);
  end
  checksum=checksum+sum(v(:));
 end
end
end
