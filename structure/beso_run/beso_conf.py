import re
import os;src=open(os.environ["BESO_DIR"]+"/beso_conf.py").read()   # clone of github.com/calculix/beso
exec(src[:src.index("elset_name =")])
path="."; path_calculix="/usr/bin/ccx"; file_name="hub.inp"
elset_name="DESIGN"
domain_optimized[elset_name]=True
domain_density[elset_name]=[2.67e-15,2.67e-9]
domain_thickness[elset_name]=[1.,1.]
domain_offset[elset_name]=0.
domain_orientation[elset_name]=[]
domain_FI[elset_name]=[[("stress_von_Mises",90e6)],[("stress_von_Mises",90.)]]
domain_material[elset_name]=["*ELASTIC\n70000e-6,0.33","*ELASTIC\n70000,0.33"]
domain_same_state[elset_name]=False
exec(src[src.index("mass_goal_ratio ="):])
mass_goal_ratio=0.30
filter_list=[["simple",6.0]]
cpu_cores=4
mass_addition_ratio=0.02; mass_removal_ratio=0.06
save_iteration_results=100; save_resulting_format="csv"
