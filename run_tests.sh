#!/bin/bash
# ==============================================================================
# InMoov ROS 2 / MoveIt 4-Tier Automated Test Suite Runner
# ==============================================================================
set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${WS_DIR}"

MODE="auto"
TIER=""
EXTRA_ARGS=""

show_help() {
    echo "Usage: ./run_tests.sh [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  --docker          Force running tests inside Docker container (inmoov_ros2:latest)"
    echo "  --host            Force running tests locally on host Python environment"
    echo "  --tier <1|2|3|4>  Run only the specified test tier"
    echo "  -v, --verbose     Enable verbose pytest output"
    echo "  -h, --help        Show this help message"
    echo ""
    echo "Examples:"
    echo "  ./run_tests.sh --docker"
    echo "  ./run_tests.sh --host --tier 1"
    echo "  ./run_tests.sh -v"
}

# Parse command line arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        --docker)
            MODE="docker"
            shift
            ;;
        --host)
            MODE="host"
            shift
            ;;
        --tier)
            TIER="$2"
            shift 2
            ;;
        -v|--verbose)
            EXTRA_ARGS="${EXTRA_ARGS} -v"
            shift
            ;;
        -h|--help)
            show_help
            exit 0
            ;;
        *)
            EXTRA_ARGS="${EXTRA_ARGS} $1"
            shift
            ;;
    esac
done

# Map tier to pytest keyword expression if requested
if [ -n "${TIER}" ]; then
    case "${TIER}" in
        1)
            EXTRA_ARGS="${EXTRA_ARGS} -k TestTier1"
            ;;
        2)
            EXTRA_ARGS="${EXTRA_ARGS} -k TestTier2"
            ;;
        3)
            EXTRA_ARGS="${EXTRA_ARGS} -k TestTier3"
            ;;
        4)
            EXTRA_ARGS="${EXTRA_ARGS} -k TestTier4"
            ;;
        *)
            echo "Error: Invalid tier '${TIER}'. Must be 1, 2, 3, or 4."
            exit 1
            ;;
    esac
fi

echo "======================================================================"
echo " Starting InMoov 4-Tier Automated Test Suite"
echo " Workspace: ${WS_DIR}"
echo " Mode:      ${MODE}"
if [ -n "${TIER}" ]; then
    echo " Tier:      Tier ${TIER}"
fi
echo "======================================================================"

# Determine execution mode
if [ "${MODE}" = "auto" ]; then
    if command -v docker &> /dev/null && docker image inspect inmoov_ros2:latest &> /dev/null; then
        MODE="docker"
    else
        MODE="host"
    fi
fi

if [ "${MODE}" = "docker" ]; then
    echo ">> Executing inside Docker container (inmoov_ros2:latest)..."
    docker run --rm \
        -v "${WS_DIR}:${WS_DIR}" \
        -w "${WS_DIR}" \
        inmoov_ros2 bash -c \
        "source /opt/ros/humble/setup.bash && source install/setup.bash 2>/dev/null || true && python3 -m pytest tests/test_inmoov_integrity.py ${EXTRA_ARGS}"
else
    echo ">> Executing on host Python environment..."
    if command -v pytest &> /dev/null; then
        pytest tests/test_inmoov_integrity.py ${EXTRA_ARGS}
    else
        python3 -m pytest tests/test_inmoov_integrity.py ${EXTRA_ARGS}
    fi
fi

echo "======================================================================"
echo " InMoov Test Suite Run Completed Successfully!"
echo "======================================================================"
