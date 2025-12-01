#!/bin/bash
# ----------------------------------------------------------------------------
# Satellite Simulation Data Generation Script for Interactive salloc Session
# - Run simulation 30 times to get about 21,000 decisions
# ----------------------------------------------------------------------------

echo "----------------------------------------"
echo "Satellite Simulation Data Generation"
echo "----------------------------------------"

# Output directories
mkdir -p logs
mkdir -p data/normal
mkdir -p data/jamming
mkdir -p data/compromised
mkdir -p data/mixed

# Define which scenario each run will use (30 total)
SCENARIOS=(
    # 12 normal runs (40%)
    "normal" "normal" "normal" "normal" "normal" "normal"
    "normal" "normal" "normal" "normal" "normal" "normal"
    
    # 8 jamming runs (27%)
    "jamming" "jamming" "jamming" "jamming" 
    "jamming" "jamming" "jamming" "jamming"
    
    # 6 compromised runs (20%)
    "compromised" "compromised" "compromised" 
    "compromised" "compromised" "compromised"
    
    # 4 mixed runs (13%)
    "mixed" "mixed" "mixed" "mixed"
)
# -----------------------------
# Simulation parameters
# -----------------------------
SIM_TIME=120
TARGET_DECISIONS=700
NS3_DIR="${HOME}/ns3_workspace/ns-3-dev"  

# Check ns-3 directory
if [ ! -d "$NS3_DIR" ]; then
    echo "ERROR: ns-3 directory not found: $NS3_DIR"
    exit 1
fi

cd $NS3_DIR || exit 1
echo "Working directory: $(pwd)"
echo "----------------------------------------"

# Enable ns-3 logging
export NS_LOG=SatelliteSimulation=level_all

# -----------------------------
# Run simulations
# -----------------------------
for RUN_ID in {0..29}; do
    SCENARIO=${SCENARIOS[$RUN_ID]}
    SEED=$((RUN_ID + 1000))
    OUTPUT_FILE="data/${SCENARIO}/run_${RUN_ID}.csv"
    
    echo "----------------------------------------"
    echo "Run ID: $RUN_ID"
    echo "Scenario: $SCENARIO"
    echo "Simulation time: $SIM_TIME"
    echo "Target decisions: $TARGET_DECISIONS"
    echo "Random seed: $SEED"
    echo "Output file: $OUTPUT_FILE"
    echo "----------------------------------------"

    ./ns3 run "scratch/simulation \
        --scenario=${SCENARIO} \
        --simTime=${SIM_TIME} \
        --targetDecisions=${TARGET_DECISIONS} \
        --output=${OUTPUT_FILE} \
        --runId=${RUN_ID} \
        --seed=${SEED}"

    if [ $? -eq 0 ]; then
        echo "Simulation completed successfully!"
        if [ -f "${OUTPUT_FILE}" ]; then
            NUM_DECISIONS=$(($(wc -l < "${OUTPUT_FILE}") - 1))
            FILE_SIZE=$(du -h "${OUTPUT_FILE}" | cut -f1)
            echo "Output file size: ${FILE_SIZE}, decisions: ${NUM_DECISIONS}"
        else
            echo "WARNING: Output file not found: ${OUTPUT_FILE}"
        fi
    fi

done

echo "----------------------------------------"
echo "Combining all data files..."
echo "----------------------------------------"

# Create combined file
find data -name "*.csv" -type f | head -1 | xargs head -1 > combined_all_data.csv

# Append all data
find data -name "*.csv" -type f | while read file; do
    tail -n +2 "$file" >> combined_all_data.csv
done

TOTAL_LINES=$(($(wc -l < combined_all_data.csv) - 1))
echo "Combined file created: combined_all_data.csv"
echo "Total routing decisions: ${TOTAL_LINES}"
echo "----------------------------------------"

exit 0
