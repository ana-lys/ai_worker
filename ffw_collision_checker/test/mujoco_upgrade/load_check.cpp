// load_check.cpp: load every scene*.xml given on the command line with the
// MuJoCo this file is compiled against, run mj_forward + 500 mj_step, and
// print one CSV row per scene. Used by run.sh to compare MuJoCo versions.
#include <mujoco/mujoco.h>

#include <chrono>
#include <cmath>
#include <cstdio>

int main(int argc, char **argv) {
  std::printf("version,scene,ok,nq,nv,nbody,ngeom,nsite,nu,ncon0,step_us,nan,energy_like,error\n");
  for (int i = 1; i < argc; ++i) {
    char err[1000] = "";
    mjModel *m = mj_loadXML(argv[i], nullptr, err, sizeof(err));
    const char *name = argv[i];
    for (const char *p = argv[i]; *p; ++p) if (*p == '/') name = p + 1;
    if (!m) {
      for (char *p = err; *p; ++p) if (*p == ',' || *p == '\n') *p = ' ';
      std::printf("%s,%s,0,,,,,,,,,,,%s\n", mj_versionString(), name, err);
      continue;
    }
    mjData *d = mj_makeData(m);
    mj_forward(m, d);
    const int ncon0 = d->ncon;
    auto t0 = std::chrono::steady_clock::now();
    const int steps = 500;
    for (int k = 0; k < steps; ++k) mj_step(m, d);
    double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / steps;
    bool nan = false;
    double s = 0;
    for (int k = 0; k < m->nq; ++k) { if (!std::isfinite(d->qpos[k])) nan = true; }
    for (int k = 0; k < m->nv; ++k) { if (!std::isfinite(d->qvel[k])) nan = true; s += d->qvel[k] * d->qvel[k]; }
    std::printf("%s,%s,1,%d,%d,%d,%d,%d,%d,%d,%.1f,%d,%.6g,%s\n", mj_versionString(), name, m->nq, m->nv,
                m->nbody, m->ngeom, m->nsite, m->nu, ncon0, us, nan ? 1 : 0, s, err[0] ? "warning" : "");
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  return 0;
}
