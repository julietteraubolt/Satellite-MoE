#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/mobility-module.h"

#include <iostream>
#include <fstream>
#include <vector>
#include <random>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <algorithm>

using namespace ns3;
using namespace std;

NS_LOG_COMPONENT_DEFINE("SatelliteSimulation");
/******************************************************************************
 * CONSTANTS
 *****************************************************************************/
static const uint32_t NUM_SATELLITES      = 48;         // # of satellites 
static const uint32_t NUM_GROUND_STATIONS = 5;          // # of ground stations 
static const uint32_t MAX_HOPS            = 4;          // For padding sake 
static const double   FREQUENCY           = 12.0e9;     // 12 GHz 
static const double   ALTITUDE            = 550.0;      // km for LEO
static const double   ORBITAL_PERIOD      = 95.0;       // minutes
static const double   ORBITAL_VELOCITY    = 7.5;        // km/s
static const double   EARTH_RADIUS        = 6371.0;     // km
static const double   SPEED_OF_LIGHT      = 299792.458; // km/s

/******************************************************************************
 * DATA STRUCTURES
 *****************************************************************************/

 // Struct for holding a satellite's info 
 struct SatelliteState {
    uint32_t satelliteID; 
    double   latitude; 
    double   longitude; 
    double   altitude; 
    double   speed; 
    Vector   velocity; 
};

// Struct for holding ground station info 
struct GroundStation {
    uint32_t groundStationID;
    double   latitude; 
    double   longitude;
    double   altitude; 
    string   location;
};

// 
struct NextHopFeatures {
    // metadata 
    uint32_t nextSatID; // The satellite this hop would be to     
    bool     isValid;   // real hope option or padding?

    // Physical features 
    double islDistance;      // inter-sat link distance 
    double elevationAngle;   // angle between next sat and GS
    double dopplerShift;     // frequency shift 
    double propogationDelay; // singal prop time
    double rainFade;         // atmospheric attenuation
    double handoverProb;     // probability of a handover
    double gsVisTime;        // time left of GS visibility 

    // Netowrk features 
    double   snr;            // signal-to-noise ratio  
    double   latency;        // end-to-end latency
    double   packetLossRate; // 0-1 ratio of packet loss
    double   bandwidth;      // available bandwidth
    double   linkUtiliz;     // link utilization 
    double   jitter;         // latency variation
    double   linkStability;  // 0-1 stability metric 
    double   avgLaten60s;    // 60s avg latency 
    double   stdLaten60s;    // 60s latency std deviation
    bool     los;            // line of sight available?
    uint32_t queueLen;       // queue occupancy (packets)

    // Security & Aomaly features 
    double anomalyScore;       // 0-1 stat for anomolay detection 
    double interferenceLvl;    // RF interference
    double snrDeviation;       // SNR deviation from expected     
    bool   lossSpike;          // Recent loss increase
    bool   latencyAnomaly;     // Unusual latency detected
    bool   isJammed;           // Ground truth for training, not a feature!
    bool   isCompromised;      // Ground truth for training, not a feature!
    double snrToInterference;  // SNR - interference (attack indicator)
    double latencyRatio;       // latency/propagation (detects extra delays)
    double effectiveBandwidth; // bandwidth * (1-loss) (actual throughput)
    double compositeAnomaly;   // Combined anomaly indicator

    // Labels
    double performanceScore; // routing score for non-secure-aware 
    double securityScore;    // routing score for secure-aware
};

struct RoutingDecision {
    // metadata 
    double   timestamp;    // simulation time 
    uint32_t runID;        // for organization purposes
    uint32_t seed;         // [BETTER UNDERSTAND THIS]
    uint32_t sourceSatID;  // source satellite for the decision 
    uint32_t destGSID;     // destination ground station 
    string   scenario;     // NORMAL, JAMMING< COMPROMISED, MIXED
    uint32_t numValidHops; // how many actual valid hops (2-4)

    // Labels in various formats just to be safe for later 
    vector<NextHopFeatures> hops;   // 4 hop options (some may be padding)
    uint32_t optimalHopSec;         // secure-aware hop 
    uint32_t optimalHopNonSec;      // non-secure-aware hop 
    vector<double> hopsNonSecScore; // Vector of scores for non-secire-aware 
    vector<double> hopsSecScore;    // Vector of scores for secure-aware 
    
};

/******************************************************************************
 * GLOBALS (NOW THAT DATA STRUCTURES DEFINED)
 *****************************************************************************/
static std::mt19937 g_rng;           // random number generator 

// simulation settings 
static string   g_scenario = "normal";    // set via cl for simulation situation
static double   g_simulationTime = 120.0; // length of simulation 
static uint32_t g_targetDecisions = 700;  // try to get this many routing dec. 
static string   g_outputFile = "routing_decisions.csv";

// Run metadata
static uint32_t g_runId = 0;
static uint32_t g_seed = 0;

// Vectors for the simulation details
static vector<SatelliteState>  g_satelliteStates;  // Track states of sats
static vector<GroundStation>   g_groundStations;   // Track states of gs
static vector<RoutingDecision> g_routingDecisions; // Collect the routing dec. 
static set<uint32_t> g_jammedLinks;   // set of jammed links by IDs
static set<uint32_t> g_compromisedSats; // set of compromised satellites by IDS
// Latency History avg of last 60s for each link 
// Map: (sat A, sat B) -> vector of latencies 
static map<pair<uint32_t, uint32_t>, vector<double>> g_latencyHist; 

/******************************************************************************
 * HELPER FUNCTIONS 
 *****************************************************************************/

// Physical Helper Functions: 
// - CalcGreatCircleDistance
// - CalcISLDistance
// - CalcElevationAngle
// - CalcDopplerShift
// - CalcRainFade
// - CalcGSVisibilityTime
// - CalcHandoverProbability

/*****************************************************************************  
 * Great Circle Distance/Haversine: distance between two lat/lon points with 
 * the Haversine formula (calculate distance on a sphere)
 * 
 * Params: 
 *  - lat1  : latitude of first sat (degrees)
 *  - long1 : longitude of first sat (degrees)
 *  - lat2  : latitude of second sat (degrees)
 *  - long2 : longitude of second sat (degrees)
 * 
 * Returns: 
 *  - distance : Distance between the two sats
 ******************************************************************************/
double CalcGreatCircleDistance(double lat1, double long1, double lat2, double long2) {
    // Convert degrees to radians 
    double lat1Rad = lat1 * M_PI / 180.0; 
    double long1Rad = long1 * M_PI / 180.0;
    double lat2Rad = lat2 * M_PI / 180.0;
    double long2Rad = long2 * M_PI / 180.0;

    // Haversine formula 
    double dlat  = lat2Rad - lat1Rad; 
    double dlong = long2Rad - long1Rad; 

    double a = sin(dlat / 2.0) * sin(dlat / 2.0) + 
               cos(lat1Rad) * cos(lat2Rad) * 
               sin(dlong / 2.0) * sin(dlong / 2.0); 
                
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

    double distance = EARTH_RADIUS * c; 

    return distance; 
}

/*****************************************************************************  
 * Inter-satellite Link Distance: 3D distance between two satellites (accounts
 * for the altitude)
 * 
 * Params: 
 * - sat1 : first satellite state
 * - sat2 : second satellite state 
 * 
 * Returns: 
 * - islDistance : 3D distance between 2 stats
 ******************************************************************************/
double CalcISLDistance(const SatelliteState& sat1, const SatelliteState& sat2) {
    // Convert lat/long to 3D Cartesian coordinates for both satellites
    // IMPORTANT: Satellites orbit at altitude, NOT on Earth's surface!
    
    // Distance from Earth's center to each satellite
    double r1 = EARTH_RADIUS + sat1.altitude;  // ~6371 + 550 = 6921 km
    double r2 = EARTH_RADIUS + sat2.altitude;  // ~6371 + 550 = 6921 km
    
    // Convert latitude/longitude from degrees to radians
    double lat1_rad = sat1.latitude * M_PI / 180.0;
    double lon1_rad = sat1.longitude * M_PI / 180.0;
    double lat2_rad = sat2.latitude * M_PI / 180.0;
    double lon2_rad = sat2.longitude * M_PI / 180.0;
    
    // Convert to 3D Cartesian coordinates (x, y, z)
    // Using spherical to Cartesian conversion
    double x1 = r1 * cos(lat1_rad) * cos(lon1_rad);
    double y1 = r1 * cos(lat1_rad) * sin(lon1_rad);
    double z1 = r1 * sin(lat1_rad);
    
    double x2 = r2 * cos(lat2_rad) * cos(lon2_rad);
    double y2 = r2 * cos(lat2_rad) * sin(lon2_rad);
    double z2 = r2 * sin(lat2_rad);
    
    // Calculate Euclidean distance in 3D space
    double dx = x2 - x1;
    double dy = y2 - y1;
    double dz = z2 - z1;
    
    double islDistance = sqrt(dx*dx + dy*dy + dz*dz);
    
    return islDistance;  
}
 
/*****************************************************************************  
 * Elevation Angle: angle from the ground station to the satellite (higher 
 * angles means better links)
 * 
 * Params: 
 * - gsLat   : ground station latitude 
 * - gsLong  : ground station longitude 
 * - gsAlt   : ground station altitude 
 * - satLat  : satellite latitude 
 * - satLong : satellite longitude 
 * - satAlt  : satellite altitude 
 * 
 * Returns: 
 * - elevAngle : elevation angle where 0 = horizon and 90 = directly above 
 ******************************************************************************/
double CalcElevationAngle(const GroundStation& gs, const SatelliteState& sat) {
    // Start with great circle distance 
    double surfaceDist = CalcGreatCircleDistance(gs.latitude, gs.longitude, sat.latitude, sat.longitude); 

    double altDiff = sat.altitude - gs.altitude; 
    double hypotenuse = sqrt(surfaceDist * surfaceDist + altDiff * altDiff); 

    // simplified calculation for angle since we ignore earth curvature 
    double elevAngle = asin(sat.altitude / hypotenuse) * 180.0 / M_PI; 

    // Make sure non-negative 
    return max(0.0, elevAngle);
}

/*******************************************************************************
 * Doppler Shift: Satellites moving relative to gs cause frequency shifts
 * 
 * Params: 
 * - sat : Satellite state (contains velocity)
 * - gs  : GS state
 * 
 * Returns: 
 * - dopplerShift : Hz(positive = approaching, negative = going away)
 ******************************************************************************/
double CalcDopplerShift(const SatelliteState& sat, const GroundStation& gs) {
    // Calculate radial velocity component (simplified with no vector proj.)    
    
    // Angular difference between satellite and ground station
    double angularDiff = abs(sat.latitude - gs.latitude);
    
    // Radial velocity component (velocity * cos(angle))
    double radialVelocity = sat.speed * cos(angularDiff * M_PI / 180.0);
    
    // Doppler shift formula: Δf = (v/c) * f
    double dopplerShift = (radialVelocity / SPEED_OF_LIGHT) * FREQUENCY;
    
    return dopplerShift; 
}

/********************************************************************************
 * Rain Fade (atmospheric attenuation): simplified based on elevation angle
 * Lower elevation angles = longer path through atmosphere = more attenuation
 * 
 * Params: 
 * - elevationAngle : itself 
 * 
 * Returns:
 * - Rain fade in db  
 ******************************************************************************/
double CalcRainFade(double elevationAngle) {
    // Simple model    
    if (elevationAngle < 5.0) {
        return 5.0 + uniform_real_distribution<double>(2.0, 8.0)(g_rng);
    } else if (elevationAngle < 10.0) {
        return 3.0 + uniform_real_distribution<double>(1.0, 4.0)(g_rng);
    } else if (elevationAngle < 20.0) {
        return 1.5 + uniform_real_distribution<double>(0.5, 2.0)(g_rng);
    } else {
        return 0.3 + uniform_real_distribution<double>(0.0, 1.0)(g_rng);
    }
}

/*******************************************************************************
 * Remaining Ground Station Visibility Time: using elevation angle and
 * satellite velocity
 * 
 * Params: 
 * - elevationAngle : elevation angle
 * - velocity       : satellite velocity
 * 
 * Returns: 
 * visTime : estimated visibility time remaining
 ******************************************************************************/
double CalcGSVisibilityTime(double elevationAngle, double velocity) {
    // Simplified, not using orbital mechanics!    
    double maxVisTime = 600.0;  // ~10 minutes max
    double visFraction = elevationAngle / 90.0;  // 0 to 1
    
    // The 7.5 is to address if some are going faster or slower then there 
    // is like a way to account for that as that would mean more or less 
    // time and the 7.5 is what the velocity should be 
    return maxVisTime * visFraction * (7.5 / velocity);
}

/*******************************************************************************
 * Handover Probability: for when satellite moves out of view
 * 
 * Params: 
 * - elevationAngle : elevation angle
 * - velocity       : satellite velocity
 * 
 * Returns: 
 * - probability of handover in next 30s (0-1)
 ******************************************************************************/
double CalcHandoverProbability(double elevationAngle, double velocity) {
    // Low elevation + high velocity = high handover probability
    // Again not an exact science, but good enough for what we are doing 
    if (elevationAngle < 10.0) {
        return 0.7 + 0.3 * uniform_real_distribution<double>(0.0, 1.0)(g_rng);
    } else if (elevationAngle < 20.0) {
        return 0.3 + 0.4 * uniform_real_distribution<double>(0.0, 1.0)(g_rng);
    } else {
        return 0.05 + 0.1 * uniform_real_distribution<double>(0.0, 1.0)(g_rng);
    }
}

// Network Helper Functions: 
// - CalcSNR
// - CalcPropagationDelay
// - CalcLatency
// - CalcPacketLossRate
// - UpdateLatencyHistory
// - GetLatencyStats

/*******************************************************************************
 * SNR (Signal-to-Noise Ratio): estimated with distance and elevation (Real SNR
 * wouljd depend on transmit power, antenna gains, noise figure, etc.) 
 * 
 * Params:
 * - distance       : Link distance 
 * - elevationAngle : Elevation angle 
 * - isJammed       : Is the link being jammed
 * 
 * Returns: 
 * - SNR in dB
 ******************************************************************************/
double CalcSNR(double distance, double elevationAngle, bool isJammed) {
    // Free Space Path Loss: SNR decreases with distance
    // Base SNR at 1000 km: ~25 dB
    double pathLoss = 20.0 * log10(distance / 1000.0);  // dB loss relative to 1000km
    
    double baseSNR = 30.0 - pathLoss;
    
    // Elevation bonus (higher elevation = less atmospheric loss)
    double elevationBonus = (elevationAngle / 90.0) * 5.0;
    baseSNR += elevationBonus;
    
    // Add some random fading
    baseSNR += normal_distribution<double>(0.0, 2.0)(g_rng);
    
    // Apply jamming effect (significant SNR reduction)
    if (isJammed) {
        double jammingPower = uniform_real_distribution<double>(12.0, 18.0)(g_rng);
        baseSNR -= jammingPower;
    }
    
    return max(0.0, baseSNR);
}

/*******************************************************************************
 * Propagation Delay: it takes time for packet to get to satellite
 * 
 * Params:
 * - distance : obvious
 * 
 * Returns: 
 * - Propagation delay in ms
 ******************************************************************************/
double CalcPropagationDelay(double distance) {
    return (distance / SPEED_OF_LIGHT) * 1000.0;  // Convert to ms
}

/*******************************************************************************
 * End-to-end Latency: consists of propagation, processing, and queuing
 * 
 * Params: 
 * - propDelay     : propagation delay 
 * - queueLength   : queue length
 * - isCompromised : is the satellite compromised (adds processing delay)?
 * 
 * Returns:
 * - latency in milliseconds
 ******************************************************************************/
double CalcLatency(double propDelay, uint32_t queueLength, bool isCompromised) {
    // Propagation delay 
    double totalLatency = propDelay;
    
    // Processing delay (normally ~1-2ms per hop)
    double processingDelay = 1.5 + uniform_real_distribution<double>(0.0, 0.5)(g_rng);
    
    // If compromised, add extra processing delay (malicious delay)
    if (isCompromised) {
        processingDelay += uniform_real_distribution<double>(15.0, 40.0)(g_rng);
    }
    
    totalLatency += processingDelay;
    
    // Queuing delay (depends on queue length)
    // Assume ~1ms per packet in queue (rough estimate)
    double queuingDelay = queueLength * 1.0;
    totalLatency += queuingDelay;
    
    return totalLatency;
}

/*******************************************************************************
 * Packet Loss Rate: 
 * 
 * Params: 
 * - snr           : signal-to-noise ratio
 * - isJammed      : is link jammed?
 * - isCompromised : is satellite compromised?
 * 
 * Returns:
 * Packet loss rate (0-1)
 ******************************************************************************/
double CalcPacketLossRate(double snr, bool isJammed, bool isCompromised) {
    // Base loss rate from SNR (lower SNR = higher loss)
    double baseLoss = 0.02;  // 2% baseline
    
    // Poor SNR increases loss
    if (snr < 10.0) {
        baseLoss += 0.05;  
    }
    
    // Jamming causes significant packet loss
    if (isJammed) {
        baseLoss += uniform_real_distribution<double>(0.20, 0.35)(g_rng);
    }
    
    // Compromised satellites drop packets maliciously
    if (isCompromised) {
        baseLoss += uniform_real_distribution<double>(0.15, 0.25)(g_rng);
    }
    
    // Can't be more than 1
    return min(1.0, baseLoss);  
}

/*******************************************************************************
 * Historical Latency: moving average over last 60s 
 * 
 * Params: 
 * - satA    : first satellite ID
 * - satB    : second satellite ID
 * - latency : newest latency measurement
 * 
 * Returns: 
 * - timestamp : Current time
 ******************************************************************************/
void UpdateLatencyHistory(uint32_t satA, uint32_t satB, double latency, double timestamp) {
    auto linkPair = make_pair(min(satA, satB), max(satA, satB));
    
    // Add new measurement
    g_latencyHist[linkPair].push_back(latency);
    
    // Keep only last ~60 measurements (assuming ~1 measurement per second)
    if (g_latencyHist[linkPair].size() > 60) {
        g_latencyHist[linkPair].erase(g_latencyHist[linkPair].begin());
    }
}

/*******************************************************************************
 * Latency Stats: 60-second average and std dev of latency for a link
 * 
 * Params: 
 * - satA : first satellite ID
 * - satB : second satellite ID
 * 
 * Returns: 
 * - Pair of (average, std_dev) in milliseconds
 ******************************************************************************/
pair<double, double> GetLatencyStats(uint32_t satA, uint32_t satB) {
    auto linkPair = make_pair(min(satA, satB), max(satA, satB));
    
    if (g_latencyHist.find(linkPair) == g_latencyHist.end() ||
        g_latencyHist[linkPair].empty()) {
        return {50.0, 5.0};  // Default values if no history
    }
    
    const auto& history = g_latencyHist[linkPair];
    
    // Calculate average
    double sum = 0.0;
    for (double val : history) {
        sum += val;
    }
    double avg = sum / history.size();
    
    // Calculate standard deviation
    double variance = 0.0;
    for (double val : history) {
        variance += (val - avg) * (val - avg);
    }
    double stdDev = sqrt(variance / history.size());
    
    return {avg, stdDev};
}

// Security Helper Functions: 
// - CalcAnomalyScore
// - CalcInterferenceLevel
// - DetectLossSpike
// - DetectLatencyAnomaly

/*******************************************************************************
 * Anomaly Score: based on deviation from expected behavior which is what a
 * real anomaly detector would compute from observable metrics
 * 
 * Params: 
 * - snr         : SNR
 * - expectedSnr : expected SNR based on geometry
 * - lossRate    : packet loss rate
 * - latency     : latency
 * - avgLatency  : historical average latency
 * 
 * Returns: 
 * - Anomaly score (0-1, higher = more anomalous)
 ******************************************************************************/
double CalcAnomalyScore(double snr, double expectedSnr, double lossRate,
                             double latency, double avgLatency) {
    double anomalyScore = 0.0;
    
    // SNR deviation contributes to anomaly
    double snrDeviation = abs(snr - expectedSnr);
    if (snrDeviation > 5.0) {
        anomalyScore += 0.3;
    }
    
    // High loss rate is anomalous
    if (lossRate > 0.10) {
        anomalyScore += 0.3;
    }
    
    // Latency spike is anomalous
    if (avgLatency > 1.0 && latency > avgLatency * 1.5) {
        anomalyScore += 0.3;
    }
    
    // Add some noise
    anomalyScore += uniform_real_distribution<double>(0.0, 0.1)(g_rng);
    
    anomalyScore = max(0.0, min(1.0, anomalyScore));
    
    return anomalyScore;
}

/*******************************************************************************
 * Interference level: RF power from jamming or other sources
 * 
 * Params: 
 * - isJammed : ss link being jammed?
 * 
 * Returns: 
 * - Interference level in dBm (more negative = less interference)
 ******************************************************************************/
double CalcInterferenceLevel(bool isJammed) {
    if (isJammed) {
        // High interference during jamming
        return uniform_real_distribution<double>(-75.0, -60.0)(g_rng);
    } else {
        // Normal background interference
        return uniform_real_distribution<double>(-100.0, -90.0)(g_rng);
    }
}

/*******************************************************************************
 * Detect loss spike (sudden increase in packet loss)
 * 
 * @param currentLoss Current loss rate
 * @param avgLoss Historical average loss rate
 * @return True if spike detected
 ******************************************************************************/
bool DetectLossSpike(double currentLoss, double avgLoss) {
    // Spike if current loss is significantly higher than average
    double threshold = avgLoss + 0.15;  
    return currentLoss > threshold && currentLoss > 0.20;  
}

/*******************************************************************************
 * Detect latency anomaly (unusual latency)
 * 
 * Params: 
 * - currentLatency : latency
 * - avgLatency     : historical average
 * - stdLatency     : historical std deviation
 * 
 * Returns: 
 * - True if anomaly detected
 *****************************************************************************/
bool DetectLatencyAnomaly(double currentLatency, double avgLatency, double stdLatency) {
    // Anomaly if more than 2 standard deviations from mean
    return currentLatency > (avgLatency + 2.0 * stdLatency);
}

/******************************************************************************
 * INITIALIZATIONS
 *****************************************************************************/

 /*****************************************************************************
 * Initialize 20 LEO satellite constellation with realistic positions 
 *****************************************************************************/
void InitializeSatelliteConstellation() {
    NS_LOG_INFO("Initializing " << NUM_SATELLITES << " LEO satellites...");
    
    g_satelliteStates.clear();
    
    // Create satellites in multiple orbital planes (Walker constellation)
    uint32_t numPlanes = 4;  
    uint32_t satsPerPlane = NUM_SATELLITES / numPlanes;
    
    for (uint32_t plane = 0; plane < numPlanes; plane++) {
        for (uint32_t satInPlane = 0; satInPlane < satsPerPlane; satInPlane++) {
            SatelliteState sat;
            sat.satelliteID = plane * satsPerPlane + satInPlane;
            
            // Distribute satellites around orbit
            double longitudeOffset = (plane * 360.0 / numPlanes);
            double satelliteSpacing = 360.0 / satsPerPlane;
            sat.longitude = longitudeOffset + (satInPlane * satelliteSpacing);
            
            // Normalize longitude to [-180, 180]
            if (sat.longitude > 180.0){
                sat.longitude -= 360.0;
            } 
            
            // Each plane at different inclination
            double planeInclination = -30.0 + (plane * 15.0);  
            sat.latitude = planeInclination + uniform_real_distribution<double>(-3.0, 3.0)(g_rng);
            
            // All satellites at same altitude (LEO)
            sat.altitude = ALTITUDE;
            
            // Velocity: tangent to orbit (simplified)
            sat.velocity = Vector(
                ORBITAL_VELOCITY * cos(sat.latitude * M_PI / 180.0) * 1000.0, 
                ORBITAL_VELOCITY * sin(sat.latitude * M_PI / 180.0) * 1000.0,  
                0.0  
            );
            sat.speed = ORBITAL_VELOCITY;
            
            g_satelliteStates.push_back(sat);
            
            NS_LOG_DEBUG("  Satellite " << sat.satelliteID << " @ (" 
                        << sat.latitude << "°, " << sat.longitude << "°, " 
                        << sat.altitude << " km)");
        }
    }
    
    NS_LOG_INFO("Satellite constellation initialized");
}

/*******************************************************************************
 * Initialize ground stations around world 
 ******************************************************************************/
void InitializeGroundStations() {
    NS_LOG_INFO("Initializing " << NUM_GROUND_STATIONS << " ground stations...");
    
    g_groundStations.clear();
    
    // Ground station locations (major regions)
    vector<tuple<double, double, string>> locations = {
        {37.4, -122.1, "North America (Silicon Valley)"}, 
        {51.5, -0.1, "Europe (London)"},                   
        {35.7, 139.7, "Asia (Tokyo)"},                     
        {-33.9, 151.2, "Australia (Sydney)"},              
        {-23.5, -46.6, "South America (São Paulo)"}        
    };
    
    // Loop through and make them and all that 
    for (uint32_t i = 0; i < NUM_GROUND_STATIONS; i++) {
        GroundStation gs;
        gs.groundStationID = i;
        gs.latitude = get<0>(locations[i]);
        gs.longitude = get<1>(locations[i]);
        gs.location = get<2>(locations[i]);
        gs.altitude = 0.0; 
        
        g_groundStations.push_back(gs);
        
        NS_LOG_INFO("  GS " << gs.groundStationID << ": " << gs.location 
                   << " @ (" << gs.latitude << "°, " << gs.longitude << "°)");
    }
    
    NS_LOG_INFO("Ground stations initialized");
}

/*******************************************************************************
 * Initialize security events based on scenario type which determines which
 * satellites/links are under attack
 ******************************************************************************/
void InitializeSecurityEvents(string scenario) {
    NS_LOG_INFO("Initializing security events for scenario: " << scenario);
    
    g_jammedLinks.clear();
    g_compromisedSats.clear();
    
    if (scenario == "jamming") {
        // Jam 15-25% of potential ISLs
        // approximate this by jamming random satellite pairs
        double intensity = uniform_real_distribution<double>(0.0, 1.0)(g_rng);
        uint32_t numJammedLinks;
        
        if (intensity < 0.33) {
            numJammedLinks = 2;  // Light jamming (10%)
        } else if (intensity < 0.67) {
            numJammedLinks = 4;  // Moderate (20%)
        } else {
            numJammedLinks = 6;  // Heavy (30%)
        }
        
        for (uint32_t i = 0; i < numJammedLinks; i++) {
            // Create a jammed link ID (combination of two satellite IDs)
            uint32_t sat1 = uniform_int_distribution<uint32_t>(0, NUM_SATELLITES - 1)(g_rng);
            uint32_t sat2 = uniform_int_distribution<uint32_t>(0, NUM_SATELLITES - 1)(g_rng);
            if (sat1 != sat2) {
                // Store as unique link ID (encode both sat IDs)
                uint32_t linkId = min(sat1, sat2) * 100 + max(sat1, sat2);
                g_jammedLinks.insert(linkId);
            }
        }
        
        NS_LOG_INFO("  Jamming " << g_jammedLinks.size() << " inter-satellite links");
    }
    else if (scenario == "compromised") {
        // Compromise 10-20% of satellites
        uint32_t numCompromised = uniform_int_distribution<uint32_t>(2, 4)(g_rng);
        
        for (uint32_t i = 0; i < numCompromised; i++) {
            uint32_t satId = uniform_int_distribution<uint32_t>(0, NUM_SATELLITES - 1)(g_rng);
            g_compromisedSats.insert(satId);
        }
        
        NS_LOG_INFO("  Compromised " << g_compromisedSats.size() << " satellites");
    }
    else if (scenario == "mixed") {
        // Both jamming and compromised, but at lower rates
        uint32_t numJammedLinks = uniform_int_distribution<uint32_t>(2, 3)(g_rng);
        uint32_t numCompromised = uniform_int_distribution<uint32_t>(1, 2)(g_rng);
        
        // Jam some links
        for (uint32_t i = 0; i < numJammedLinks; i++) {
            uint32_t sat1 = uniform_int_distribution<uint32_t>(0, NUM_SATELLITES - 1)(g_rng);
            uint32_t sat2 = uniform_int_distribution<uint32_t>(0, NUM_SATELLITES - 1)(g_rng);
            if (sat1 != sat2) {
                uint32_t linkId = min(sat1, sat2) * 100 + max(sat1, sat2);
                g_jammedLinks.insert(linkId);
            }
        }
        
        // Compromise some satellites
        for (uint32_t i = 0; i < numCompromised; i++) {
            uint32_t satId = uniform_int_distribution<uint32_t>(0, NUM_SATELLITES - 1)(g_rng);
            g_compromisedSats.insert(satId);
        }
        
        NS_LOG_INFO("  Mixed attack: " << g_jammedLinks.size() << " jammed, " 
                   << g_compromisedSats.size() << " compromised");
    }
    // else: "normal" scenario has no attacks
    
    NS_LOG_INFO("Security events initialized");
}

/*******************************************************************************
 * Update satellite positions simulating the satellites moving in their orbits
 * 
 * Params:
 * - deltaTime : Time elapsed since last update (seconds)
 ******************************************************************************/
void UpdateSatellitePositions(double deltaTime) {
    // Each satellite moves along its orbit, moving them in longitude (east-west) based on orbital velocity
    
    // Degrees per second based on orbital velocity and altitude
    double degreesPerSecond = (ORBITAL_VELOCITY / (2.0 * M_PI * (EARTH_RADIUS + ALTITUDE))) * 360.0;
    
    for (auto& sat : g_satelliteStates) {
        // Update longitude (satellites move "around" Earth)
        sat.longitude += degreesPerSecond * deltaTime;
        
        // Wrap longitude to stay in [-180, 180] range
        if (sat.longitude > 180.0) {
            sat.longitude -= 360.0;
        }
        if (sat.longitude < -180.0) {
            sat.longitude += 360.0;
        }
        
        // Add small perturbations to latitude (orbital precession, etc.)
        sat.latitude += normal_distribution<double>(0.0, 0.01)(g_rng);
        
        // Keep latitude in reasonable bounds
        sat.latitude = max(-85.0, min(85.0, sat.latitude));
    }
}

/******************************************************************************
 * COMPUTE THE NEXT HOP
 *****************************************************************************/

 /******************************************************************************
 * Compute all features for one potential next-hop satellite
 * Basically calculate all the features based on current state
 * 
 * ParamsL 
 * - sourceSat Source satellite making the routing decision
 * - nextSatId ID of the next-hop satellite we're evaluating
 * - destGs Destination ground station
 * - currentTime Current simulation time
 * 
 * Returns:
 * - NextHopFeatures structure with all features computed
 ******************************************************************************/
NextHopFeatures ComputeNextHopFeatures(const SatelliteState& sourceSat,
                                     uint32_t nextSatId,
                                     const GroundStation& destGs,
                                     double currentTime) {
    NextHopFeatures hop;
    hop.nextSatID = nextSatId;
    hop.isValid = true;  // This is a real hop (not padding)
    
    // Get the next-hop satellite's state
    const SatelliteState& nextSat = g_satelliteStates[nextSatId];
    
    // PHYSICAL/ORBITAL FEATURES 
    // - ISL 
    // - Elevation Angle
    // - Doppler Shift
    // - Prop delay 
    // - Rain Fade 
    // - Handover prob
    // - GS visibility 
    // - los available 
    
    // Inter-satellite link distance (km)
    hop.islDistance = CalcISLDistance(sourceSat, nextSat);
    
    // Elevation angle from next satellite to destination ground station (degrees)
    hop.elevationAngle = CalcElevationAngle(destGs, nextSat);
    
    // Doppler shift (Hz)
    hop.dopplerShift = CalcDopplerShift(nextSat, destGs);
    
    // Propagation delay - ISL + downlink (ms)
    double islDelay = CalcPropagationDelay(hop.islDistance);
    double downlinkDistance = CalcGreatCircleDistance(
        nextSat.latitude, nextSat.longitude,
        destGs.latitude, destGs.longitude
    );
    // Account for altitude in downlink distance
    downlinkDistance = sqrt(downlinkDistance * downlinkDistance + 
                                 nextSat.altitude * nextSat.altitude);
    double downlinkDelay = CalcPropagationDelay(downlinkDistance);
    hop.propogationDelay = islDelay + downlinkDelay;
    
    // Rain fade (dB) - based on elevation angle to GS
    hop.rainFade = CalcRainFade(hop.elevationAngle);
    
    // Handover probability (0-1)
    hop.handoverProb = CalcHandoverProbability(hop.elevationAngle, nextSat.speed);
    
    // Ground station visibility time remaining (seconds)
    hop.gsVisTime = CalcGSVisibilityTime(hop.elevationAngle, nextSat.speed);
    
    
    // Line of sight available (yes or no)
    // LOS requires elevation > 10 degrees
    hop.los = (hop.elevationAngle > 10.0);
    
    // NETWORK PERFORMANCE FEATURES 
    // - SNR
    // - Queue Length
    // - Latency 
    // - Packet Loss Rate 
    // - bandwidth 
    // - link utilization 
    // - jitter 
    // - link stability 
    // - historical latency avg 
    // - historitcal latency std dev

    // Check if this link is jammed or satellite is compromised (not features)
    uint32_t linkId = min(sourceSat.satelliteID, nextSatId) * 100 + max(sourceSat.satelliteID, nextSatId);
    hop.isJammed = (g_jammedLinks.find(linkId) != g_jammedLinks.end());
    hop.isCompromised = (g_compromisedSats.find(nextSatId) != g_compromisedSats.end());
    
    // SNR (dB) - affected by distance, elevation, and jamming
    double expectedSnr = 20.0 + (hop.elevationAngle / 90.0) * 5.0 - 
                        (hop.islDistance / 1000.0) * 2.0;
    hop.snr = CalcSNR(hop.islDistance, hop.elevationAngle, hop.isJammed);
    
    // Queue length (packets) - simulate current queue state
    // Higher queues near compromised satellites or during high traffic
    hop.queueLen = uniform_int_distribution<uint32_t>(5, 80)(g_rng);
    if (hop.isCompromised) {
        hop.queueLen += 20;  // Compromised satellites have longer queues
    }
    
    // Latency (ms) - propagation + processing + queuing
    hop.latency = CalcLatency(hop.propogationDelay, hop.queueLen, hop.isCompromised);
    
    // Packet loss rate (0-1)
    hop.packetLossRate = CalcPacketLossRate(hop.snr, hop.isJammed, hop.isCompromised);
    
    // Available bandwidth (Mbps) - degraded by high loss
    double baseBandwidth = 100.0;  // 100 Mbps base capacity
    hop.bandwidth = baseBandwidth * (1.0 - hop.packetLossRate) * 
                   (hop.los ? 1.0 : 0.3);  // Reduced without LOS
    
    // Link utilization (0-1) - how busy is the link?
    hop.linkUtiliz = uniform_real_distribution<double>(0.2, 0.8)(g_rng);
    if (hop.isCompromised || hop.isJammed) {
        hop.linkUtiliz += 0.15;  // Attacks cause congestion
    }
    hop.linkUtiliz = min(1.0, hop.linkUtiliz);
    
    // Jitter (ms) - latency variation
    hop.jitter = 2.0 + uniform_real_distribution<double>(0.0, 5.0)(g_rng);
    if (hop.isCompromised) {
        hop.jitter += 8.0;  // Compromised satellites have high jitter
    }
    
    // Link stability (0-1) - how stable is this link over time?
    hop.linkStability = 0.8 - (hop.handoverProb * 0.5) - (hop.jitter / 50.0);
    hop.linkStability = max(0.0, min(1.0, hop.linkStability));
    
    // Historical latency statistics (avg and std dev over 60s)
    UpdateLatencyHistory(sourceSat.satelliteID, nextSatId, hop.latency, currentTime);
    auto latencyStats = GetLatencyStats(sourceSat.satelliteID, nextSatId);
    hop.avgLaten60s = latencyStats.first;
    hop.stdLaten60s = latencyStats.second;
    
    // SECURITY/ANOMALY FEATURES (6 features)
    // - Anomoly score 
    // - Interference level 
    // - SNR deviation 
    // - loss spike 
    // - latency anonoly
    
    // Anomaly score (0-1) - statistical anomaly detection
    hop.anomalyScore = CalcAnomalyScore(
        hop.snr, expectedSnr, hop.packetLossRate, 
        hop.latency, hop.avgLaten60s
    );
    
    // Interference level (dBm) - RF interference measurement
    hop.interferenceLvl = CalcInterferenceLevel(hop.isJammed);
    
    // SNR deviation from expected (dB)
    hop.snrDeviation = expectedSnr - hop.snr;
    
    // Loss spike (boolean -> 0/1) - sudden loss increase
    double avgLoss = 0.03;  // Assume 3% average loss in normal conditions
    hop.lossSpike = DetectLossSpike(hop.packetLossRate, avgLoss);
    
    // Latency anomaly (boolean -> 0/1) - unusual latency
    hop.latencyAnomaly = DetectLatencyAnomaly(
        hop.latency, hop.avgLaten60s, hop.stdLaten60s
    );
    
    // SNR-to-Interference Ratio - high SNR but high interference = likely jamming
    hop.snrToInterference = hop.snr - hop.interferenceLvl;    
    
    // Latency Ratio (actual latency / expected propagation)
    hop.latencyRatio = hop.latency / (hop.propogationDelay + 1.0);
    hop.latencyRatio = min(5.0, hop.latencyRatio); 
    
    // Effective Bandwidth (throughput accounting for losses)
    hop.effectiveBandwidth = hop.bandwidth * (1.0 - hop.packetLossRate);
    
    // Composite Anomaly Score
    hop.compositeAnomaly = 
        hop.anomalyScore * 0.35 +
        (hop.lossSpike ? 0.30 : 0.0) +
        (hop.latencyAnomaly ? 0.25 : 0.0) +
        (abs(hop.snrDeviation) > 5.0 ? 0.10 : 0.0);
    hop.compositeAnomaly = min(1.0, max(0.0, hop.compositeAnomaly));
    // ROUTING SCORES (for label generation)

    // Performance-only score (non-secur-aware labels)
    hop.performanceScore = 
        (hop.snr / 30.0) * 0.25 +               // SNR quality
        (100.0 / (hop.latency + 1.0)) * 0.25 +  // Speed (inverted latency)
        (1.0 - hop.packetLossRate) * 0.20 +     // Reliability
        (hop.bandwidth / 100.0) * 0.10 +        // Capacity
        (hop.los ? 0.10 : 0.0) +       // LOS bonus
        (hop.elevationAngle / 90.0) * 0.10;     // Good geometry
    
    // Security-aware score (secure-aware labels)
    hop.securityScore = 
        (hop.snr / 30.0) * 0.20 +               // SNR quality
        (100.0 / (hop.latency + 1.0)) * 0.20 +  // Speed
        (1.0 - hop.packetLossRate) * 0.15 +     // Reliability
        (hop.bandwidth / 100.0) * 0.08 +        // Capacity
        (hop.los ? 0.08 : 0.0) +       // LOS bonus
        (hop.elevationAngle / 90.0) * 0.08 +    // Good geometry
        (hop.isJammed ? -0.60 : 0.0) +          // Heavy penalty for jamming
        (hop.isCompromised ? -0.50 : 0.0) +     // Heavy penalty for compromise
        (-0.21 * hop.anomalyScore);             // Penalty for anomalies
    
    return hop;
}

/******************************************************************************
 * COMPUTE ROUTING DECISION
 *****************************************************************************/

void ValidateRoutingDecision(RoutingDecision& decision) {
    
    //Check for and fix any inf/nan values in scores
    for (uint32_t i = 0; i < MAX_HOPS; i++) {
        auto& hop = decision.hops[i];
        
        // Check anomaly score
        if (std::isinf(hop.anomalyScore) || std::isnan(hop.anomalyScore)) {
            hop.anomalyScore = 1.0;  // Max anomaly if calculation failed
        }
        
        // Check performance score
        if (std::isinf(hop.performanceScore) || std::isnan(hop.performanceScore)) {
            NS_LOG_WARN("Invalid performance score detected, recalculating...");
            hop.performanceScore = -1000.0;  // Mark as invalid
        }
        
        // Check security score
        if (std::isinf(hop.securityScore) || std::isnan(hop.securityScore)) {
            NS_LOG_WARN("Invalid security score detected, recalculating...");
            hop.securityScore = -1000.0;  // Mark as invalid
        }
    }
}

/*******************************************************************************
 * Generate one complete routing decision with all features and labels
 * This is called periodically during the simulation
 * 
 * @param currentTime Current simulation time (seconds)
 ******************************************************************************/
void GenerateRoutingDecision(double currentTime) {
    RoutingDecision decision;
    
    // metadata
    decision.timestamp = currentTime;
    decision.runID = g_runId;
    decision.seed = g_seed;
    decision.scenario = g_scenario;
    
    // Choose source satellite and dest gruond station 
    
    // Randomly select a source satellite that's making a routing decision
    decision.sourceSatID = uniform_int_distribution<uint32_t>(
        0, NUM_SATELLITES - 1
    )(g_rng);
    
    // Randomly select a destination ground station
    decision.destGSID = uniform_int_distribution<uint32_t>(
        0, NUM_GROUND_STATIONS - 1
    )(g_rng);
    
    const SatelliteState& sourceSat = g_satelliteStates[decision.sourceSatID];
    const GroundStation& destGs = g_groundStations[decision.destGSID];
        
    // How many real next-hop options does this satellite have?
    decision.numValidHops = uniform_int_distribution<uint32_t>(2, 4)(g_rng);
    
    // Select closer satellites that are good candidates
    vector<pair<double, uint32_t>> satelliteDistances;  // (distance, satID)

    for (uint32_t i = 0; i < NUM_SATELLITES; i++) {
        if (i != decision.sourceSatID) {
            const SatelliteState& candidateSat = g_satelliteStates[i];
            double dist = CalcISLDistance(sourceSat, candidateSat);
            satelliteDistances.push_back({dist, i});
        }
    }

    // Sort by distance (closest first)
    sort(satelliteDistances.begin(), satelliteDistances.end());

    // Take the closest 6-8 satellites as candidates
    uint32_t numCandidates = min(8, (int)satelliteDistances.size());
    vector<uint32_t> candidateSatellites;
    for (uint32_t i = 0; i < numCandidates; i++) {
        candidateSatellites.push_back(satelliteDistances[i].second);
    }

    // Shuffle and take first numValidHops
    shuffle(candidateSatellites.begin(), candidateSatellites.end(), g_rng);
    vector<uint32_t> selectedNextHops(
        candidateSatellites.begin(),
        candidateSatellites.begin() + decision.numValidHops
    );
    
    // Get features for each next-hop option 
    decision.hops.clear();
    decision.hopsNonSecScore.clear();
    decision.hopsSecScore.clear();
    
    for (uint32_t i = 0; i < MAX_HOPS; i++) {
        if (i < decision.numValidHops) {
            // This is a real next-hop option
            uint32_t nextSatId = selectedNextHops[i];
            NextHopFeatures hop = ComputeNextHopFeatures(
                sourceSat, nextSatId, destGs, currentTime
            );
            
            decision.hops.push_back(hop);
            decision.hopsNonSecScore.push_back(hop.performanceScore);
            decision.hopsSecScore.push_back(hop.securityScore);
        } else {
            // This is padding (no real hop here)
            NextHopFeatures paddingHop;
            paddingHop.isValid = false;
            paddingHop.nextSatID = 999;  // Sentinel value
            
            // Set all features to sentinel values
            paddingHop.islDistance = -1.0;
            paddingHop.elevationAngle = -1.0;
            paddingHop.dopplerShift = 0.0;
            paddingHop.propogationDelay = 0.0;
            paddingHop.rainFade = 0.0;
            paddingHop.handoverProb = 0.0;
            paddingHop.gsVisTime = 0.0;
            paddingHop.los = false;
            paddingHop.snr = -1.0;
            paddingHop.latency = -1.0;
            paddingHop.packetLossRate = 0.0;
            paddingHop.bandwidth = 0.0;
            paddingHop.queueLen = 0;
            paddingHop.linkUtiliz = 0.0;
            paddingHop.jitter = 0.0;
            paddingHop.linkStability = 0.0;
            paddingHop.avgLaten60s = 0.0;
            paddingHop.stdLaten60s = 0.0;
            paddingHop.anomalyScore = 0.0;
            paddingHop.interferenceLvl = -100.0;
            paddingHop.snrDeviation = 0.0;
            paddingHop.lossSpike = false;
            paddingHop.latencyAnomaly = false;
            paddingHop.snrToInterference = 0.0;
            paddingHop.latencyRatio = 0.0;
            paddingHop.effectiveBandwidth = 0.0;
            paddingHop.compositeAnomaly = 0.0;
            paddingHop.isJammed = false;
            paddingHop.isCompromised = false;
            paddingHop.anomalyScore = 0.0; 
            paddingHop.interferenceLvl = -100.0;
            paddingHop.snrToInterference = 0.0;
            paddingHop.latencyRatio = 0.0;
            paddingHop.effectiveBandwidth = 0.0;
            paddingHop.compositeAnomaly = 0.0;
            paddingHop.performanceScore = -1000.0; // Very neg so never chosen
            paddingHop.securityScore = -1000.0;
            
            decision.hops.push_back(paddingHop);
            decision.hopsNonSecScore.push_back(-1000.0);
            decision.hopsSecScore.push_back(-1000.0);
        }
    }
    
    // Get labels
    
    // Find optimal hop based on non-secure-aware score
    decision.optimalHopNonSec = 0;
    double maxNonSecScore = decision.hopsNonSecScore[0];
    for (uint32_t i = 1; i < MAX_HOPS; i++) {
        if (decision.hopsNonSecScore[i] > maxNonSecScore) {
            maxNonSecScore = decision.hopsNonSecScore[i];
            decision.optimalHopNonSec = i;
        }
    }
    
    // Find optimal hop based on secure-aware score
    decision.optimalHopSec = 0;
    double maxSecScore = decision.hopsSecScore[0];
    for (uint32_t i = 1; i < MAX_HOPS; i++) {
        if (decision.hopsSecScore[i] > maxSecScore) {
            maxSecScore = decision.hopsSecScore[i];
            decision.optimalHopSec = i;
        }
    }
    
    // Save the decision
    ValidateRoutingDecision(decision);
    g_routingDecisions.push_back(decision);
    
    // Show progress sometimes 
    if (g_routingDecisions.size() % 100 == 0) {
        NS_LOG_INFO("Collected " << g_routingDecisions.size() << " routing decisions");
    }
}

/******************************************************************************
 * SIMULATION DRIVER 
 *****************************************************************************/

/*******************************************************************************
 * Controlling functoin to generate routing decisions and update states and such
 * Happens repeatedly throughout sim
 ******************************************************************************/
void RoutingDecisionCallback() {
    // Get current simulation time
    double currentTime = Simulator::Now().GetSeconds();
    
    // Update satellite positions (they're orbiting!)
    static double lastUpdateTime = 0.0;
    double deltaTime = currentTime - lastUpdateTime;
    UpdateSatellitePositions(deltaTime);
    lastUpdateTime = currentTime;
    
    // Generate one routing decision
    GenerateRoutingDecision(currentTime);
    
    // Schedule next decision
    // want to collect g_targetDecisions over g_simulationTime
    double interval = g_simulationTime / g_targetDecisions;
    
    if (currentTime < (g_simulationTime - interval)) {
        Simulator::Schedule(Seconds(interval), &RoutingDecisionCallback);
    }
}

/******************************************************************************
 * WRITE DATA
 *****************************************************************************/

 /******************************************************************************
 * Write all collected routing decisions to two CSV files, one for
 * non-security, one for security-aware
 ******************************************************************************/
void WriteDataToCSV() {
    NS_LOG_INFO("Writing data to CSV files...");
    
    // write dataset    
    ofstream out(g_outputFile);
    
    if (!out.is_open()) {
        NS_LOG_INFO("Could not open file: " << g_outputFile);
        return;
    }

    // One header with ALL features
    out << "timestamp,run_id,seed,source_sat_id,dest_gs_id,scenario,num_valid_hops";
    
    for (uint32_t i = 0; i < MAX_HOPS; i++) {
        // Metadata
        out << ",hop_valid_" << i << ",next_sat_id_" << i;
        
        // Physical features (8)
        out << ",isl_distance_" << i << ",elevation_angle_" << i 
            << ",doppler_shift_" << i << ",propagation_delay_" << i
            << ",rain_fade_" << i << ",handover_prob_" << i
            << ",gs_visibility_time_" << i << ",los_available_" << i;
        
        // Network features (9)
        out << ",snr_" << i << ",latency_" << i << ",packet_loss_rate_" << i
            << ",bandwidth_" << i << ",queue_length_" << i
            << ",link_utilization_" << i << ",jitter_" << i
            << ",link_stability_" << i << ",avg_latency_60s_" << i
            << ",std_latency_60s_" << i;
        
        // Security features (5)
        out << ",anomaly_score_" << i << ",interference_level_" << i
            << ",snr_deviation_" << i << ",loss_spike_" << i
            << ",latency_anomaly_" << i;
        
        // Derived features (4)
        out << ",snr_to_interference_" << i << ",latency_ratio_" << i
            << ",effective_bandwidth_" << i << ",composite_anomaly_" << i;
        
        // Ground truth (for analysis/visualization - not model input)
        out << ",is_jammed_" << i << ",is_compromised_" << i;
    }
    
    // Labels
    out << ",optimal_hop_nonsec,optimal_hop_sec";
    
    // Add score columns for analysis
    for (uint32_t i = 0; i < MAX_HOPS; i++) {
        out << ",hop_score_nonsec_" << i << ",hop_score_sec_" << i;
    }
    
    out << endl;
    
    for (const auto& decision : g_routingDecisions) {
        // Write everything once
        out << decision.timestamp << "," << decision.runID << "," << decision.seed
            << "," << decision.sourceSatID << "," << decision.destGSID
            << "," << decision.scenario << "," << decision.numValidHops;
        
        for (const auto& hop : decision.hops) {
            // Metadata (2 values)
            out << "," << (hop.isValid ? 1 : 0)
                << "," << hop.nextSatID;
            
            // Physical features (8 values)
            out << "," << hop.islDistance 
                << "," << hop.elevationAngle
                << "," << hop.dopplerShift 
                << "," << hop.propogationDelay
                << "," << hop.rainFade 
                << "," << hop.handoverProb
                << "," << hop.gsVisTime 
                << "," << (hop.los ? 1 : 0);
            
            // Network features (10 values)
            out << "," << hop.snr 
                << "," << hop.latency 
                << "," << hop.packetLossRate
                << "," << hop.bandwidth 
                << "," << hop.queueLen
                << "," << hop.linkUtiliz 
                << "," << hop.jitter
                << "," << hop.linkStability 
                << "," << hop.avgLaten60s
                << "," << hop.stdLaten60s;
            
            // Security features (5 values)
            out << "," << hop.anomalyScore 
                << "," << hop.interferenceLvl
                << "," << hop.snrDeviation 
                << "," << (hop.lossSpike ? 1 : 0)
                << "," << (hop.latencyAnomaly ? 1 : 0);
            
            // Derived features (4 values)
            out << "," << hop.snrToInterference 
                << "," << hop.latencyRatio
                << "," << hop.effectiveBandwidth 
                << "," << hop.compositeAnomaly;
            
            // Ground truth (2 values)
            out << "," << (hop.isJammed ? 1 : 0) 
                << "," << (hop.isCompromised ? 1 : 0);
        }
        
        out << "," << decision.optimalHopNonSec << "," << decision.optimalHopSec;
        
        for (uint32_t i = 0; i < MAX_HOPS; i++) {
            out << "," << decision.hopsNonSecScore[i] << "," << decision.hopsSecScore[i];
        }
        
        out << endl;
    }
    
    out.close();

    NS_LOG_INFO("Dataset written to: " << g_outputFile);
    NS_LOG_INFO("  " << g_routingDecisions.size() << " routing decisions");
    
    NS_LOG_INFO("Data writing complete!");
}


/******************************************************************************
 * MAIN
 *****************************************************************************/
 int main(int argc, char *argv[]) {
    
    // parse command line args
    CommandLine cmd;
    cmd.AddValue("scenario", "Scenario type: normal, jamming, compromised, mixed", g_scenario);
    cmd.AddValue("simTime", "Simulation time in seconds", g_simulationTime);
    cmd.AddValue("targetDecisions", "Target number of routing decisions to collect",  g_targetDecisions);
    cmd.AddValue("output", "Output CSV filename", g_outputFile);
    cmd.AddValue("runId", "Run ID for batch simulations", g_runId);
    cmd.AddValue("seed", "Random seed (0 = auto)", g_seed);
    cmd.Parse(argc, argv);
    
    // Random number stuff    
    if (g_seed == 0) {
        // generate seed
        g_seed = random_device{}();
    }
    g_rng.seed(g_seed);
    
    // Also set ns-3's RNG (for any ns-3 internal randomness)
    RngSeedManager::SetSeed(g_seed);
    RngSeedManager::SetRun(g_runId);
    
    // Log simulation dets    
    NS_LOG_INFO("-------------------------------------------------------");
    NS_LOG_INFO("Satellite MoE Data Generation");
    NS_LOG_INFO("Configuration:");
    NS_LOG_INFO("  Scenario: " << g_scenario);
    NS_LOG_INFO("  Simulation time: " << g_simulationTime << " seconds");
    NS_LOG_INFO("  Target decisions: " << g_targetDecisions);
    NS_LOG_INFO("  Output file: " << g_outputFile);
    NS_LOG_INFO("  Run ID: " << g_runId);
    NS_LOG_INFO("  Random seed: " << g_seed);
    NS_LOG_INFO("-------------------------------------------------------");
    
    // Initialize sim 
    // Initialize satellite constellation (20 LEO satellites)
    InitializeSatelliteConstellation();
    // Initialize ground stations (5 globally distributed)
    InitializeGroundStations();
    // Initialize security events based on scenario
    InitializeSecurityEvents(g_scenario);
    
    NS_LOG_INFO("-------------------------------------------------------");
    NS_LOG_INFO("Starting data collection...");
    
    // Schedule routing decision generations    
    // Start generating routing decisions at t=0
    Simulator::Schedule(Seconds(0.0), &RoutingDecisionCallback);
    
    // Run simulation    
    // Set simulation stop time
    Simulator::Stop(Seconds(g_simulationTime));
    
    // Run the simulation!
    Simulator::Run();
    
    // Post processing
    
    NS_LOG_INFO("-------------------------------------------------------");
    NS_LOG_INFO("Simulation complete!");
    NS_LOG_INFO("Collected " << g_routingDecisions.size() << " routing decisions");
    
    // Write data to CSV files
    WriteDataToCSV();
    
    // Clean up ns-3 simulator
    Simulator::Destroy();
    
    NS_LOG_INFO("-------------------------------------------------------");
    NS_LOG_INFO("Simulation finished successfully :D");
    NS_LOG_INFO("-------------------------------------------------------");
    
    return 0;
}
