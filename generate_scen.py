import sys

sys.path.insert(0, ".")

from assets.instance_generator import generate_scen_files

map_file = "assets/random-32-32-20.map"
agent_counts = [50, 100, 200]
generate_scen_files(map_file, agent_counts)
print("Generated scen files for agent counts:", agent_counts)
