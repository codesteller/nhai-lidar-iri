#!/bin/bash
# Test runner script for nhai-lidar-iri project

set -e

# Colors for output
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${YELLOW}=== NHAI Lidar IRI Test Runner ===${NC}\n"

# Parse arguments
TEST_PATH="${1:-tests/}"
VERBOSE="${2:--v}"

if [ "$1" == "--help" ] || [ "$1" == "-h" ]; then
    echo "Usage: ./run_tests.sh [TEST_PATH] [PYTEST_ARGS]"
    echo ""
    echo "Examples:"
    echo "  ./run_tests.sh                              # Run all tests"
    echo "  ./run_tests.sh tests/test_rosbag_reader.py  # Run specific test file"
    echo "  ./run_tests.sh tests/ -v                    # Run all with verbose output"
    echo "  ./run_tests.sh tests/ -k test_get_topics    # Run tests matching pattern"
    echo "  ./run_tests.sh tests/ --cov                 # Run with coverage report"
    exit 0
fi

# Check if pytest is available
if ! command -v pytest &> /dev/null && ! command -v python3 -m pytest &> /dev/null; then
    echo -e "${RED}✗ pytest not found. Installing...${NC}"
    pip install pytest pytest-cov
fi

echo -e "${YELLOW}Running tests from: ${TEST_PATH}${NC}"
echo -e "${YELLOW}Args: ${VERBOSE}${NC}\n"

# Run pytest (try pytest command first, fallback to python3 -m pytest)
if command -v pytest &> /dev/null; then
    PYTEST_CMD="pytest"
else
    PYTEST_CMD="python3 -m pytest"
fi

if ${PYTEST_CMD} "${TEST_PATH}" ${VERBOSE}; then
    echo -e "\n${GREEN}✓ All tests passed!${NC}"
    exit 0
else
    echo -e "\n${RED}✗ Some tests failed${NC}"
    exit 1
fi
