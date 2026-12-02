import subprocess
import sys

# ============================================================
# Configuration: Enable / disable individual steps
# ============================================================

BUILD_DIRECTORY = "/workspaces/edu_ros2/build/edu_fleet/test/mecanum_path_controller/"  # absolute path to the build directory
WORKSPACE_DIRECTORY = "/workspaces/edu_ros2" # absolute path to the workspace directory (where colcon build should run)
LOG_FILE = "/workspaces/edu_ros2/test.log"

# if set to True -> reroute stdout to log file
USE_LOG_FILE = False

BUILD = True
RUN_ALL_TESTS = True
RUN_SINGLE_TEST_SECTION = False

# Catch2 test case and section name
TEST_CASE = '"supercoverLine"'
SECTION = '"straight horizontal line right to left"'

# ============================================================
# Commands
# ============================================================

def build():
    """Build the edu_fleet package."""
    print("\n========== BUILD ==========")

    subprocess.run(
        ["colcon", "build", "--packages-select", "edu_fleet"],
        cwd=WORKSPACE_DIRECTORY,
        check=True,
    )


def run_all_costmap_tests():
    """Run all Catch2 tests and save output to test.log."""
    print("\n========== RUN ALL COSTMAP_HANDLER TESTS ==========")

    command = BUILD_DIRECTORY + "test_costmap_handler"

    if USE_LOG_FILE:
        with open(LOG_FILE, "w") as log_file:
            subprocess.run(
                command,
                shell=True,
                stdout=log_file,
                # check=True
            )
    else:
        subprocess.run(
            command,
            shell=True,
            # check=True
        )

def run_all_path_tests():
    """Run all Catch2 tests and save output to test.log."""
    print("\n========== RUN ALL PATH_HANDLER TESTS ==========")

    command = BUILD_DIRECTORY + "test_path_handler"

    if USE_LOG_FILE:
        with open(LOG_FILE, "w") as log_file:
            subprocess.run(
                command,
                shell=True,
                stdout=log_file,
                # check=True
            )
    else:
        subprocess.run(
            command,
            shell=True,
            # check=True
        )


def run_single_costmap_test_section():
    """Run a specific Catch2 section."""
    print("\n========== RUN SINGLE COSTMAP_HANDLER TEST SECTION ==========")


    command = BUILD_DIRECTORY + "test_costmap_handler "+TEST_CASE+" "+'--section '+SECTION

    if USE_LOG_FILE:
        with open(LOG_FILE, "w") as log_file:
            subprocess.run(
                command,
                shell=True,
                stdout=log_file,
                # check=True
            )
    else:
        subprocess.run(
            command,
            shell=True,
            # check=True
        )   

def run_single_path_test_section():
    """Run a specific Catch2 section."""
    print("\n========== RUN SINGLE PATH_HANDLER TEST SECTION ==========")


    command = BUILD_DIRECTORY + "test_path_handler "+TEST_CASE+" "+'--section '+SECTION

    if USE_LOG_FILE:
        with open(LOG_FILE, "w") as log_file:
            subprocess.run(
                command,
                shell=True,
                stdout=log_file,
                # check=True
            )
    else:
        subprocess.run(
            command,
            shell=True,
            # check=True
        ) 


# ============================================================
# Main
# ============================================================

if __name__ == "__main__":

    try:
        if BUILD:
            build()

        if RUN_ALL_TESTS:
            run_all_costmap_tests()
            run_all_path_tests()

        if RUN_SINGLE_TEST_SECTION:
            run_single_path_test_section()

        print("\n========== FINISHED ==========")

    except subprocess.CalledProcessError as e:
        print(f"\nCommand failed with exit code {e.returncode}")
        sys.exit(e.returncode)