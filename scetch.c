struct Point {
    int x;
    int y;
};

struct robot_state {
    struct Point;
    int orientation;
};

// ~~~ State variables ~~~
int are_we_parallel = 0/1;
int have_we_found_new_shelf_during_scan = 0/1;
int shelf_scanned = 6/7;

// ~~~~~~~~~~~~~~~~~~~~~~~~~


// Stage 1

while (parallel orientation is not reached) {
    scan();

    if (no shelf) {
        moveCloserToAwall();

        if (cliffTriggered) {
            getParallel();
        }
        continue;
    } else if (shelf detected) {
        reachIdealPostion()
        classifyInventory();
        getParallel();
    }

}

// Stage 2;

while (wall is not finished) {
    scan();

    if (shelf_detected) {
        if (shelf_is_straight()) {
            reachIdealPostion();
            classifyInventory();
            finish_this_wall();
        } else {
            reachIdealPostion()
            classifyInventory();
        }
    // Shelf is not detected:
    } else {
        mover_forward_a_little();
    }
}
