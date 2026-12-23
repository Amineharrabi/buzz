// OKVIS2-X can save and load debug pictures. We never do, and leaving these two functions out of OpenCV's
// image-file module saves about 300 MB of libraries on the drone.
#include <opencv2/imgcodecs.hpp>

namespace cv {

bool imwrite(const String&, InputArray, const std::vector<int>&) { return false; }
Mat imread(const String&, int) { return {}; }

}  // namespace cv
