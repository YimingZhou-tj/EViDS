import os
import tempfile
import unittest

from run_discovery import discover_run


class RunDiscoveryTests(unittest.TestCase):
    def test_resolves_current_run_from_carsim_simfile_macros(self):
        with tempfile.TemporaryDirectory() as root:
            data = os.path.join(root, "CarSim_Data")
            run_dir = os.path.join(data, "Results", "Run_current")
            program = os.path.join(root, "CarSim_Prog")
            solver = os.path.join(program, "Programs", "solvers", "carsim_64.dll")
            os.makedirs(run_dir)
            os.makedirs(os.path.dirname(solver))
            run_all = os.path.join(run_dir, "Run_all.par")
            open(run_all, "wb").close()
            open(solver, "wb").close()
            simfile = os.path.join(data, "simfile.sim")
            with open(simfile, "w", encoding="utf-8") as stream:
                stream.write("SET_MACRO $(ROOT_FILE_NAME)$ Run_current\n")
                stream.write("INPUT Results\\$(ROOT_FILE_NAME)$\\Run_all.par\n")
                stream.write("DATADIR {}\\\n".format(data))
                stream.write("DLLFILE {}\n".format(solver))
            found = discover_run(simfile)
            self.assertEqual(found["baseline_uuid"], "Run_current")
            self.assertEqual(found["source_run_all"], os.path.abspath(run_all))
            self.assertEqual(found["solver_dll"], os.path.abspath(solver))

    def test_resolves_carsim_2019_absolute_input_with_explicit_solver(self):
        with tempfile.TemporaryDirectory() as root:
            run_dir = os.path.join(root, "Results", "Run_2019")
            solver = os.path.join(root, "Programs", "solvers", "carsim_64.dll")
            os.makedirs(run_dir)
            os.makedirs(os.path.dirname(solver))
            run_all = os.path.join(run_dir, "Run_all.par")
            open(run_all, "wb").close()
            open(solver, "wb").close()
            simfile = os.path.join(root, "simfile.sim")
            with open(simfile, "w", encoding="utf-8") as stream:
                stream.write("SIMFILE\nINPUT {}\nVEHICLE_CODE i_i\nEND\n".format(run_all))

            found = discover_run(simfile, solver)

            self.assertEqual(found["baseline_uuid"], "Run_2019")
            self.assertEqual(found["source_run_all"], os.path.abspath(run_all))
            self.assertEqual(found["solver_dll"], os.path.abspath(solver))
            self.assertEqual(found["vehicle_code"], "i_i")

    def test_explicit_64_bit_solver_overrides_simfile_32_bit_dll(self):
        with tempfile.TemporaryDirectory() as root:
            run_dir = os.path.join(root, "Results", "Run_current")
            os.makedirs(run_dir)
            run_all = os.path.join(run_dir, "Run_all.par")
            open(run_all, "wb").close()
            solver32 = os.path.join(root, "carsim_32.dll")
            solver64 = os.path.join(root, "carsim_64.dll")
            open(solver32, "wb").close()
            open(solver64, "wb").close()
            simfile = os.path.join(root, "simfile.sim")
            with open(simfile, "w", encoding="utf-8") as stream:
                stream.write("INPUT {}\nDLLFILE {}\n".format(run_all, solver32))

            found = discover_run(simfile, solver64)

            self.assertEqual(found["solver_dll"], os.path.abspath(solver64))


if __name__ == "__main__":
    unittest.main()
