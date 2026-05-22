
"""
Fully automated SUMO + TraCI + Q-Learning
- Auto-generates all XML files
- Auto-calls netconvert to build road network
- Trains headlessly (no pop-up windows during training)
- Opens SUMO-GUI once after training to visualize the learned policy
- No manual file creation needed
"""

import os
import sys
import random
import subprocess
import numpy as np

# ============================================================
# 0. Find SUMO
# ============================================================
def find_sumo_home():
    h = os.environ.get("SUMO_HOME")
    if h and os.path.isdir(h):
        return h
    for p in [
        r"C:\Program Files (x86)\Eclipse\Sumo",
        r"C:\Program Files\Eclipse\Sumo",
        r"C:\Sumo",
        "/usr/share/sumo",
        "/usr/local/share/sumo",
    ]:
        if os.path.isdir(p):
            return p
    print("[ERROR] Cannot find SUMO! Please set the SUMO_HOME environment variable.")
    sys.exit(1)

SUMO_HOME = find_sumo_home()
print(f"[OK] SUMO_HOME = {SUMO_HOME}")

# Add tools to path
tools = os.path.join(SUMO_HOME, "tools")
if tools not in sys.path:
    sys.path.insert(0, tools)

try:
    import traci
    print("[OK] traci imported successfully")
except ImportError:
    print("[ERROR] Failed to import traci. Please check your SUMO installation.")
    sys.exit(1)

# Find executables
def find_bin(name):
    import shutil
    f = shutil.which(name)
    if f:
        return f
    for ext in ["", ".exe"]:
        p = os.path.join(SUMO_HOME, "bin", name + ext)
        if os.path.isfile(p):
            return p
    return None

SUMO_BIN       = find_bin("sumo")        # headless, used for training
SUMO_GUI_BIN   = find_bin("sumo-gui")    # GUI, used only for visualization
NETCONVERT_BIN = find_bin("netconvert")

if not SUMO_BIN:
    print("[ERROR] Cannot find sumo executable.")
    sys.exit(1)
if not NETCONVERT_BIN:
    print("[ERROR] Cannot find netconvert.")
    sys.exit(1)
if not SUMO_GUI_BIN:
    print("[WARN] Cannot find sumo-gui. Visualization will be skipped.")

print(f"[OK] sumo       = {SUMO_BIN}")
print(f"[OK] sumo-gui   = {SUMO_GUI_BIN}")
print(f"[OK] netconvert = {NETCONVERT_BIN}")

# ============================================================
# 1. Generate all XML files (written by Python, no manual creation)
# ============================================================
WORK_DIR = os.path.dirname(os.path.abspath(__file__))

def write_file(filename, content):
    path = os.path.join(WORK_DIR, filename)
    with open(path, "w", encoding="utf-8") as f:
        f.write(content)
    print(f"[OK] Generated {filename}")
    return path

# nodes
write_file("nodes.nod.xml", """\
<?xml version="1.0" encoding="UTF-8"?>
<nodes>
    <node id="center" x="0"    y="0"    type="traffic_light"/>
    <node id="north"  x="0"    y="200"  type="dead_end"/>
    <node id="south"  x="0"    y="-200" type="dead_end"/>
    <node id="east"   x="200"  y="0"    type="dead_end"/>
    <node id="west"   x="-200" y="0"    type="dead_end"/>
</nodes>
""")

# edges
write_file("edges.edg.xml", """\
<?xml version="1.0" encoding="UTF-8"?>
<edges>
    <edge id="north_in"  from="north"  to="center" numLanes="1" speed="13.89"/>
    <edge id="south_in"  from="south"  to="center" numLanes="1" speed="13.89"/>
    <edge id="east_in"   from="east"   to="center" numLanes="1" speed="13.89"/>
    <edge id="west_in"   from="west"   to="center" numLanes="1" speed="13.89"/>
    <edge id="north_out" from="center" to="north"  numLanes="1" speed="13.89"/>
    <edge id="south_out" from="center" to="south"  numLanes="1" speed="13.89"/>
    <edge id="east_out"  from="center" to="east"   numLanes="1" speed="13.89"/>
    <edge id="west_out"  from="center" to="west"   numLanes="1" speed="13.89"/>
</edges>
""")

# ============================================================
# 2. Call netconvert to generate net.xml
# ============================================================
net_file = os.path.join(WORK_DIR, "simple.net.xml")
nod_file = os.path.join(WORK_DIR, "nodes.nod.xml")
edg_file = os.path.join(WORK_DIR, "edges.edg.xml")

print("\n[...] Running netconvert to generate road network...")
result = subprocess.run(
    [NETCONVERT_BIN,
     "--node-files", nod_file,
     "--edge-files", edg_file,
     "--output-file", net_file,
     "--tls.guess", "true",
     "--no-warnings"],
    capture_output=True, text=True
)
if result.returncode != 0 or not os.path.isfile(net_file):
    print("[ERROR] netconvert failed:")
    print(result.stdout)
    print(result.stderr)
    sys.exit(1)
print("[OK] simple.net.xml generated successfully")

# ============================================================
# 3. Start SUMO once to query real edge IDs, then generate rou.xml
# ============================================================
print("\n[...] Starting SUMO to query real edge IDs...")

cfg_tmp = os.path.join(WORK_DIR, "_tmp_probe.sumocfg")
write_file("_tmp_probe.sumocfg", f"""\
<?xml version="1.0" encoding="UTF-8"?>
<configuration>
    <input>
        <net-file value="{net_file}"/>
    </input>
    <time><begin value="0"/><end value="1"/></time>
    <report><no-step-log value="true"/><no-warnings value="true"/></report>
</configuration>
""")

traci.start([SUMO_BIN, "-c", cfg_tmp])
traci.simulationStep()

# Query all edges
all_edges = traci.edge.getIDList()
print(f"  All edges in network: {all_edges}")

# Filter out internal junction edges (starting with ":")
incoming = [e for e in all_edges if not e.startswith(":")]
print(f"  Usable edges: {incoming}")

# Determine direction (NS or EW) by coordinates
ns_edges, ew_edges = [], []
for eid in incoming:
    try:
        shape = traci.lane.getShape(eid + "_0")
        x0,y0 = shape[0]; x1,y1 = shape[-1]
        if abs(y1-y0) >= abs(x1-x0):
            ns_edges.append(eid)
        else:
            ew_edges.append(eid)
    except:
        pass

# Keep only edges entering the intersection
def is_incoming_to_center(eid):
    try:
        return traci.edge.getToJunction(eid) == "center"
    except:
        return False

ns_in  = [e for e in ns_edges if is_incoming_to_center(e)]
ew_in  = [e for e in ew_edges if is_incoming_to_center(e)]
ns_out = [e for e in ns_edges if not is_incoming_to_center(e)]
ew_out = [e for e in ew_edges if not is_incoming_to_center(e)]

print(f"  NS incoming: {ns_in},  outgoing: {ns_out}")
print(f"  EW incoming: {ew_in},  outgoing: {ew_out}")

traci.close()
os.remove(cfg_tmp)  # Remove temporary config file

if not ns_in or not ew_in:
    print("[ERROR] Cannot identify edge directions. Please check the road network.")
    sys.exit(1)

# ============================================================
# 4. Generate rou.xml (using real edge IDs queried above)
# ============================================================
ns_i, ns_o = ns_in[0],  ns_out[0]  if ns_out  else ns_in[0]
ew_i, ew_o = ew_in[0],  ew_out[0]  if ew_out  else ew_in[0]
# Reverse directions
ns_i2 = ns_in[1]  if len(ns_in)>1  else ns_in[0]
ew_i2 = ew_in[1]  if len(ew_in)>1  else ew_in[0]
ns_o2 = ns_out[1] if len(ns_out)>1 else ns_o
ew_o2 = ew_out[1] if len(ew_out)>1 else ew_o

rou_content = f"""\
<?xml version="1.0" encoding="UTF-8"?>
<routes>
    <vType id="car" accel="2.6" decel="4.5" sigma="0.5" length="5" minGap="2.5" maxSpeed="13.89"/>

    <route id="r_ns"  edges="{ns_i}  {ns_o}"/>
    <route id="r_sn"  edges="{ns_i2} {ns_o2}"/>
    <route id="r_ew"  edges="{ew_i}  {ew_o}"/>
    <route id="r_we"  edges="{ew_i2} {ew_o2}"/>
"""
for i in range(15):
    rou_content += f'    <vehicle id="ns_{i}"  type="car" route="r_ns" depart="{i*4}"/>\n'
    rou_content += f'    <vehicle id="sn_{i}"  type="car" route="r_sn" depart="{i*4+2}"/>\n'
for i in range(10):
    rou_content += f'    <vehicle id="ew_{i}"  type="car" route="r_ew" depart="{i*6}"/>\n'
    rou_content += f'    <vehicle id="we_{i}"  type="car" route="r_we" depart="{i*6+3}"/>\n'
rou_content += "</routes>\n"

rou_file = write_file("simple.rou.xml", rou_content)

# ============================================================
# 5. Generate sumocfg
# ============================================================
write_file("simple.sumocfg", f"""\
<?xml version="1.0" encoding="UTF-8"?>
<configuration>
    <input>
        <net-file   value="simple.net.xml"/>
        <route-files value="simple.rou.xml"/>
    </input>
    <time>
        <begin value="0"/>
        <end value="500"/>
        <step-length value="1"/>
    </time>
    <processing>
        <ignore-route-errors value="true"/>
    </processing>
    <report>
        <no-step-log value="true"/>
        <no-warnings value="true"/>
    </report>
</configuration>
""")

# ============================================================
# 6. Query traffic light controlled lanes (for RL state)
# ============================================================
cfg_file = os.path.join(WORK_DIR, "simple.sumocfg")

def get_tl_lanes():
    """Start SUMO once to query traffic light lane directions"""
    traci.start([SUMO_BIN, "-c", cfg_file])
    traci.simulationStep()
    tl_id = traci.trafficlight.getIDList()[0]
    lanes = list(dict.fromkeys(traci.trafficlight.getControlledLanes(tl_id)))
    ns_l, ew_l = [], []
    for lane in lanes:
        try:
            shape = traci.lane.getShape(lane)
            x0,y0=shape[0]; x1,y1=shape[-1]
            if abs(y1-y0) >= abs(x1-x0):
                ns_l.append(lane)
            else:
                ew_l.append(lane)
        except:
            pass
    traci.close()
    return tl_id, ns_l, ew_l

TL_ID, NS_LANES, EW_LANES = get_tl_lanes()
print(f"\n[OK] Traffic light ID: {TL_ID}")
print(f"[OK] NS lanes: {NS_LANES}")
print(f"[OK] EW lanes: {EW_LANES}")

# ============================================================
# 7. Q-Learning Agent
# ============================================================
class QLearningAgent:
    def __init__(self):
        self.alpha = 0.1
        self.gamma = 0.95
        self.epsilon = 1.0
        self.epsilon_min = 0.05
        self.epsilon_decay = 0.95
        self.bins = [0, 1, 3, 5, 8]
        n = len(self.bins) + 1
        self.q = np.zeros((n, n, 4, 2))  # (ns_level, ew_level, phase, action)
        print(f"[OK] Q-Table shape: {self.q.shape}")

    def lvl(self, c):
        for i, b in enumerate(self.bins):
            if c <= b: return i
        return len(self.bins)

    def state(self, ns, ew, ph):
        return (self.lvl(ns), self.lvl(ew), ph % 4)

    def act(self, s):
        if random.random() < self.epsilon:
            return random.randint(0, 1)
        return int(np.argmax(self.q[s]))

    def learn(self, s, a, r, s2):
        cur = self.q[s][a]
        self.q[s][a] = cur + self.alpha*(r + self.gamma*np.max(self.q[s2]) - cur)

    def decay(self):
        self.epsilon = max(self.epsilon_min, self.epsilon*self.epsilon_decay)

# ============================================================
# 8. Run one Episode (headless, for training)
# ============================================================
def get_halting(lanes):
    return sum(traci.lane.getLastStepHaltingNumber(l) for l in lanes
               if l in traci.lane.getIDList())

def run_episode(agent):
    traci.start([SUMO_BIN, "-c", cfg_file])

    step = 0
    ACTION_INTERVAL = 10
    total_r = 0

    ph    = traci.trafficlight.getPhase(TL_ID)
    ns_q  = get_halting(NS_LANES)
    ew_q  = get_halting(EW_LANES)
    s     = agent.state(ns_q, ew_q, ph)

    try:
        while traci.simulation.getMinExpectedNumber() > 0 and step < 500:
            if step % ACTION_INTERVAL == 0:
                a = agent.act(s)
                if a == 1:
                    n_ph = len(traci.trafficlight.getAllProgramLogics(TL_ID)[0].phases)
                    traci.trafficlight.setPhase(TL_ID, (ph+1) % n_ph)

            traci.simulationStep()
            step += 1

            if step % ACTION_INTERVAL == 0:
                ph   = traci.trafficlight.getPhase(TL_ID)
                ns_q = get_halting(NS_LANES)
                ew_q = get_halting(EW_LANES)
                s2   = agent.state(ns_q, ew_q, ph)
                r    = -(ns_q + ew_q)
                total_r += r
                agent.learn(s, a, r, s2)
                s = s2

    except Exception as e:
        print(f"  [WARN] {e}")
    finally:
        try:
            traci.close()
        except:
            pass

    return total_r

# ============================================================
# 8b. Run visualization episode (sumo-gui, epsilon=0, no learning)
# ============================================================
def run_visualization(agent):
    """
    Run one episode with sumo-gui using the trained policy (epsilon=0).
    The agent only exploits what it learned - no random actions.
    """
    if not SUMO_GUI_BIN:
        print("[WARN] sumo-gui not found, skipping visualization.")
        return

    print("\n" + "="*50)
    print("  Opening SUMO-GUI to visualize trained policy...")
    print("  Press PLAY button in the toolbar to start.")
    print("  Close the SUMO window when you are done.")
    print("="*50)

    # Force epsilon=0 so the agent always uses the learned policy
    saved_epsilon = agent.epsilon
    agent.epsilon = 0.0

    try:
        # ── KEY FIX ──────────────────────────────────────────
        # 1. Remove --quit-on-end  (caused window to vanish instantly on Windows)
        # 2. Remove --start        (let user press Play, more natural for demo)
        # 3. Add    --window-size  (forces the OS to actually draw the window)
        # 4. Add a short sleep so the GUI has time to fully open before TraCI talks to it
        # ─────────────────────────────────────────────────────
        import time
        traci.start([
            SUMO_GUI_BIN,
            "-c", cfg_file,
            "--start",                    # auto-start so it runs without needing a button press
            "--delay", "50",             # 150 ms per step - easy to watch
            "--window-size", "1200,800",  # force window to appear at a visible size
        ])

        # Give the GUI a moment to render before we start sending commands
        time.sleep(1.0)

        step = 0
        ACTION_INTERVAL = 10
        total_r = 0

        ph   = traci.trafficlight.getPhase(TL_ID)
        ns_q = get_halting(NS_LANES)
        ew_q = get_halting(EW_LANES)
        s    = agent.state(ns_q, ew_q, ph)

        while traci.simulation.getMinExpectedNumber() > 0 and step < 500:
            if step % ACTION_INTERVAL == 0:
                a = agent.act(s)   # epsilon=0, always best action
                if a == 1:
                    n_ph = len(traci.trafficlight.getAllProgramLogics(TL_ID)[0].phases)
                    traci.trafficlight.setPhase(TL_ID, (ph+1) % n_ph)

            traci.simulationStep()
            step += 1

            if step % ACTION_INTERVAL == 0:
                ph   = traci.trafficlight.getPhase(TL_ID)
                ns_q = get_halting(NS_LANES)
                ew_q = get_halting(EW_LANES)
                s2   = agent.state(ns_q, ew_q, ph)
                r    = -(ns_q + ew_q)
                total_r += r
                s    = s2

        print(f"[OK] Visualization complete. Final reward: {total_r:.1f}")

    except traci.exceptions.FatalTraCIError:
        print("[INFO] SUMO-GUI window was closed by user.")
    except Exception as e:
        print(f"[WARN] Visualization error: {e}")
    finally:
        try:
            traci.close()
        except:
            pass
        agent.epsilon = saved_epsilon  # restore epsilon

# ============================================================
# 9. Main training loop
# ============================================================
def main():
    print("\n" + "="*50)
    print("  Q-Learning Traffic Light Controller Training")
    print("="*50)

    agent = QLearningAgent()
    N = 30
    rewards = []

    for ep in range(1, N+1):
        print(f"\n[Episode {ep}/{N}]  eps={agent.epsilon:.3f}", end="  ", flush=True)
        r = run_episode(agent)
        rewards.append(r)
        agent.decay()
        print(f"reward={r:.1f}")

    print("\n" + "="*50)
    print("Training complete! Rewards per episode:")
    for i, r in enumerate(rewards, 1):
        print(f"  Episode {i:2d}: {r:.1f}")
    best = rewards.index(max(rewards))+1
    print(f"  Best: Episode {best}  ({max(rewards):.1f})")
    print("="*50)
    np.save(os.path.join(WORK_DIR, "q_table.npy"), agent.q)
    print("[OK] Q-Table saved to q_table.npy")

    import matplotlib.pyplot as plt
    plt.figure(figsize=(8, 4))
    plt.plot(range(1, N+1), rewards, marker='o', color='steelblue', linewidth=2)
    plt.xlabel("Episode")
    plt.ylabel("Total Reward")
    plt.title("Q-Learning Traffic Light Control - Training Curve")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(WORK_DIR, "training_curve.png"), dpi=150)
    plt.show()
    print("[OK] Training curve saved to training_curve.png")

    # ── After training: open GUI to show the learned policy ──
    run_visualization(agent)

if __name__ == "__main__":
    main()
