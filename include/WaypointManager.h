class WaypointManager {
public:
    bool isStartRequested() { 
        return false;
    }

    static WaypointManager& instance() {
        static WaypointManager _instance;
        return _instance;
    }
};