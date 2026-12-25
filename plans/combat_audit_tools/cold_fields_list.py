import ast,json,sys
out=set()
def kern(n): return any('ti.' in ast.unparse(d) for d in n.decorator_list)
for f,pre in (('beetle_physics.py',''),('simulation.py','simulation.'),('renderer.py','renderer.')):
    st=[ast.parse(open(f,encoding='utf-8').read())]
    while st:
        q=st.pop()
        if isinstance(q,(ast.FunctionDef,ast.ClassDef)) and any('ti.' in ast.unparse(d) for d in q.decorator_list): continue
        b=None
        if isinstance(q,ast.Subscript): b,op=q.value,type(q.ctx).__name__
        elif isinstance(q,ast.AugAssign) and isinstance(q.target,ast.Subscript): b,op=q.target.value,'Load'
        elif isinstance(q,ast.Call) and isinstance(q.func,ast.Attribute) and q.func.attr in('to_numpy','from_numpy','fill'): b,op=q.func.value,q.func.attr
        if b is not None:
            nm=ast.unparse(b)
            if isinstance(b,ast.Name): out.add((pre+nm,op,f+':'+str(q.lineno)))
            elif nm.startswith(('simulation.','renderer.')) and nm.count('.')==1: out.add((nm,op,f+':'+str(q.lineno)))
        st+=list(ast.iter_child_nodes(q))
for s in range(4):
    for k in('giraffe_pivot_x','giraffe_pivot_y','body_cache_size'):
        for op in('Load','Store'): out.add((f"beetle_geo[{s}]['{k}']",op,'geo'))
json.dump(sorted(out),open(sys.argv[1],'w'))
