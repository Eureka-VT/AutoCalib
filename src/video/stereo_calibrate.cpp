// RTSP checkerboard calibration, using existing project-local OpenCV/GStreamer.
#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/highgui/highgui_c.h>
#include <future>
#include <chrono>
#include <cstdlib>
#include <json/json.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <locale>
#include <algorithm>
#include <csignal>
#include <cmath>
#include <random>

namespace fs = std::filesystem;
static volatile std::sig_atomic_t stopped = 0;
static void stop(int) { stopped = 1; }
static const cv::Size board(8, 5);
struct View { std::vector<cv::Point2f> l, r; std::string id; };
struct Fit {
    cv::Mat k[2], d[2], r, t, e, f, r1, r2, p1, p2, q;
    double mono[2]{}, stereo = 0;
    std::vector<cv::Mat> rv[2], tv[2];
};
static std::vector<cv::Point3f> object_points() {
    std::vector<cv::Point3f> p;
    for (int y=0; y<board.height; ++y) for(int x=0; x<board.width; ++x)
        p.emplace_back(x*.03f,y*.03f,0);
    return p;
}
static Json::Value mat_json(const cv::Mat &input) {
    cv::Mat m; input.convertTo(m,CV_64F);
    Json::Value a(Json::arrayValue);
    for(int y=0;y<m.rows;++y) {
        Json::Value row(Json::arrayValue);
        for(int x=0;x<m.cols;++x) {
            double v=m.at<double>(y,x);
            if(!std::isfinite(v)) throw std::runtime_error("Non-finite calibration result");
            row.append(v);
        }
        a.append(row);
    }
    return a;
}
static void save_json(const fs::path &p,const Json::Value &v) {
    std::ofstream out(p); if(!out) throw std::runtime_error("Cannot write "+p.string());
    Json::StreamWriterBuilder b; b["indentation"]="  "; out<<Json::writeString(b,v)<<'\n';
    if(!out) throw std::runtime_error("Write failed: "+p.string());
}
static void save_parameter_doc(const fs::path &dir,const Json::Value &ex) {
    const auto path=dir/"STEREO_CALIBRATION_PARAMETERS.md";
    const auto tmp=dir/"STEREO_CALIBRATION_PARAMETERS.md.tmp";
    std::ofstream out(tmp);
    out.imbue(std::locale::classic());
    out<<std::setprecision(16);
    out<<"# 双目标定参数\n\n"
       <<"单眼分辨率：" <<ex["image_size"][0].asInt()<<" × "<<ex["image_size"][1].asInt()
       <<" px｜针孔模型｜左／右为拼接画面左／右半边\n\n"
       <<"| 内参 K（px） | 左目 | 右目 |\n|---|---:|---:|\n";
    const auto &kl=ex["left_camera"]["K"], &kr=ex["right_camera"]["K"];
    const char *labels[]={"fx（水平焦距）","fy（竖直焦距）","cx（主点横坐标）","cy（主点纵坐标）"};
    for(int i=0;i<4;++i) {
        const int row=i%2, col=i<2?i:2;
        out<<"| "<<labels[i]<<" | "<<kl[row][col].asDouble()<<" | "<<kr[row][col].asDouble()<<" |\n";
    }
    out<<"\n| 畸变系数 D | 左目 | 右目 |\n|---|---:|---:|\n";
    const auto &dl=ex["left_camera"]["D"], &dr=ex["right_camera"]["D"];
    const char *names[]={"k1","k2","p1","p2","k3"};
    for(int i=0;i<5;++i)
        out<<"| "<<names[i]<<" | "<<dl[i].asDouble()<<" | "<<dr[i].asDouble()<<" |\n";
    out<<"\n**R：左目到右目的旋转矩阵**\n\n```text\n";
    for(const auto &row:ex["R_left_to_right"])
        out<<"["<<row[0].asDouble()<<", "<<row[1].asDouble()<<", "<<row[2].asDouble()<<"]\n";
    const auto &t=ex["T_left_to_right_m"];
    out<<"```\n\n**T：左目到右目的平移（m）**："
       <<"Tx = "<<t[0].asDouble()<<"，Ty = "<<t[1].asDouble()<<"，Tz = "<<t[2].asDouble()<<"\n\n"
       <<"`X_right = R * X_left + T`\n\n"
       <<"**基线 B（mm）**："<<ex["baseline_m"].asDouble()*1000<<'\n';
    out.close();
    if(!out) throw std::runtime_error("Cannot write "+path.string());
    fs::rename(tmp,path);
}
static constexpr size_t min_training_views=15;
static constexpr double max_training_rms_px=2.;
static Fit fit_intrinsics(const std::vector<View> &v, cv::Size size) {
    if(v.size()<min_training_views) throw std::runtime_error("Too few training views");
    std::vector<std::vector<cv::Point3f>> obj(v.size(),object_points());
    std::vector<std::vector<cv::Point2f>> img[2];
    for(const auto &a:v) { img[0].push_back(a.l);img[1].push_back(a.r); }
    Fit f;
    for(int eye=0;eye<2;++eye)
        f.mono[eye]=cv::calibrateCamera(obj,img[eye],size,f.k[eye],f.d[eye],f.rv[eye],f.tv[eye]);
    return f;
}
static void fit_stereo(const std::vector<View> &v,cv::Size size,Fit &f) {
    std::vector<std::vector<cv::Point3f>> obj(v.size(),object_points());
    std::vector<std::vector<cv::Point2f>> img[2];
    for(const auto &a:v) { img[0].push_back(a.l);img[1].push_back(a.r); }
    f.stereo=cv::stereoCalibrate(obj,img[0],img[1],f.k[0],f.d[0],f.k[1],f.d[1],size,
        f.r,f.t,f.e,f.f,cv::CALIB_FIX_INTRINSIC,
        cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,100,1e-7));
    cv::stereoRectify(f.k[0],f.d[0],f.k[1],f.d[1],size,f.r,f.t,
        f.r1,f.r2,f.p1,f.p2,f.q,cv::CALIB_ZERO_DISPARITY,0);
}
static double mono_error(const View &v,const Fit &f,size_t index) {
    double worst=0;
    for(int eye=0;eye<2;++eye) {
        std::vector<cv::Point2f> p;
        cv::projectPoints(object_points(),f.rv[eye][index],f.tv[eye][index],f.k[eye],f.d[eye],p);
        worst=std::max(worst,cv::norm(p,eye==0?v.l:v.r,cv::NORM_L2)/std::sqrt(p.size()));
    }
    return worst;
}
static double vertical_error(const View &v,const Fit &f) {
    std::vector<cv::Point2f> l,r;
    cv::undistortPoints(v.l,l,f.k[0],f.d[0],f.r1,f.p1);
    cv::undistortPoints(v.r,r,f.k[1],f.d[1],f.r2,f.p2);
    double sum=0; for(size_t i=0;i<l.size();++i) sum+=std::pow(l[i].y-r[i].y,2);
    return std::sqrt(sum/l.size());
}
static bool detect(const cv::Mat &image,std::vector<cv::Point2f> &corners, std::string *reason=nullptr) {
    if(reason) *reason="OK";
    cv::Mat gray,small; cv::cvtColor(image,gray,cv::COLOR_BGR2GRAY);
    double scale=std::min(1.,1280./gray.cols);
    cv::resize(gray,small,cv::Size(),scale,scale,cv::INTER_AREA);
    if(!cv::findChessboardCornersSB(small,board,corners,cv::CALIB_CB_NORMALIZE_IMAGE)) {
        corners.clear(); if(reason) *reason="Full 8x5 corner grid not found"; return false;
    }
    for(auto &p:corners) p*=float(1/scale);
    cv::cornerSubPix(gray,corners,cv::Size(4,4),cv::Size(-1,-1),
        cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.01));
    std::vector<cv::Point2f> hull; cv::convexHull(corners,hull);
    if(cv::contourArea(hull)<image.total()*.012) {
        if(reason) *reason="Board too small - move closer";
        return false;
    }
    cv::Rect roi=cv::boundingRect(corners)&cv::Rect(0,0,gray.cols,gray.rows);
    cv::Mat lap; cv::Laplacian(gray(roi),lap,CV_64F);
    cv::Scalar mean,sd;cv::meanStdDev(lap,mean,sd);
    if(sd[0]*sd[0]<40) { if(reason) *reason="Blurred - hold board still / check focus"; return false; }
    return true;
}
// Align the two grids RELATIVE to one another. Independent endpoint-x tests
// fail near vertical diagonals: tiny inter-camera changes can flip only one eye.
static bool align_pair(View &v) {
    if(v.l.size()!=40 || v.r.size()!=40) throw std::runtime_error("Expected 40 corners in both eyes");
    // Use both grid axes, not just the first-to-last diagonal.
    double score=0;
    for(int offset: {7,32}) {
        auto l=v.l[offset]-v.l[0],r=v.r[offset]-v.r[0];
        double norm=cv::norm(l)*cv::norm(r);
        if(norm<1e-6) throw std::runtime_error("Degenerate checkerboard grid");
        score+=l.dot(r)/norm;
    }
    if(std::abs(score)<1.) throw std::runtime_error("Ambiguous grid orientation; horizontal near-parallel rig required");
    if(score<0) {std::reverse(v.r.begin(),v.r.end());return true;}
    return false;
}
struct PoseDelta { double mean_px, worst_eye_rms_px; };
static PoseDelta pose_delta(const View &a,const View &b) {
    // Both eyes may switch the checkerboard's 180-degree numbering between
    // frames. Compare the two shared orderings, not independent eye flips.
    auto measure=[&](bool reverse) {
        double sum=0,worst=0;
        for(int eye=0;eye<2;++eye) {
            const auto &p=eye?a.r:a.l, &q=eye?b.r:b.l;
            double sum_sq=0;
            for(size_t i=0;i<p.size();++i) {
                const double d=cv::norm(p[i]-q[reverse?p.size()-1-i:i]);
                sum+=d;sum_sq+=d*d;
            }
            worst=std::max(worst,std::sqrt(sum_sq/p.size()));
        }
        return PoseDelta{sum/(a.l.size()+a.r.size()),worst};
    };
    const auto direct=measure(false), reverse=measure(true);
    return direct.mean_px<=reverse.mean_px?direct:reverse;
}
struct SteadyPose {
    static constexpr double max_drift_px = 5.;
    View previous;
    gint64 previous_us=0;
    bool update(const View &v,gint64 frame_us) {
        const auto elapsed=frame_us-previous_us;
        const bool steady=!previous.l.empty() && elapsed>=500000 && elapsed<=3000000
            && pose_delta(v,previous).worst_eye_rms_px<=max_drift_px;
        previous=v;previous_us=frame_us;
        return steady;
    }
    void reset() { previous=View{};previous_us=0; }
};

static const char *window_name="Stereo calibration - live preview (Q / ESC to stop)";
static bool preview_enabled() {
    const char *headless=std::getenv("STEREO_CALIBRATION_HEADLESS");
    return !(headless && std::string(headless)=="1") &&
        (std::getenv("DISPLAY") || std::getenv("WAYLAND_DISPLAY"));
}
static cv::Mat preview_image(const cv::Mat &frame,const View &corners,
        const std::vector<View> &accepted,const std::string &status,
        const std::string &left,const std::string &right,bool draw_corners) {
    cv::Mat small; cv::resize(frame,small,cv::Size(1600,450),0,0,cv::INTER_AREA);
    cv::Mat display(600,1600,CV_8UC3,cv::Scalar(25,25,25));
    small.copyTo(display(cv::Rect(0,0,1600,450)));
    const double sx=800./(frame.cols/2),sy=450./frame.rows;
    for(int eye=0;eye<2;++eye) {
        // Grid and historical sample centers help plan image coverage.
        for(int x=1;x<3;++x) cv::line(display,{eye*800+x*800/3,0},{eye*800+x*800/3,449},{90,90,90},1);
        for(int y=1;y<3;++y) cv::line(display,{eye*800,y*450/3},{eye*800+799,y*450/3},{90,90,90},1);
        for(const auto &v:accepted) {
            const auto &pts=eye?v.r:v.l;cv::Point2f center(0,0);
            for(const auto &pt:pts) center+=pt;
            center*=1.f/pts.size();
            cv::circle(display,{int(eye*800+center.x*sx),int(center.y*sy)},5,{0,220,255},2);
        }
        if(draw_corners) {
            auto pts=eye?corners.r:corners.l;
            for(auto &pt:pts) {pt.x=float(eye*800+pt.x*sx);pt.y=float(pt.y*sy);}
            if(pts.size()==40) cv::drawChessboardCorners(display,board,pts,true);
        }
    }
    cv::line(display,{800,0},{800,449},{255,255,255},2);
    auto label=[&](const std::string &text,int y,cv::Scalar color) {
        cv::putText(display,text,{15,y},cv::FONT_HERSHEY_SIMPLEX,.65,color,1,cv::LINE_AA);
    };
    label("Accepted "+std::to_string(accepted.size())+" / 30 | "+status,478,{0,255,255});
    label("LEFT SLOT: "+left,507,{230,230,230});label("RIGHT SLOT: "+right,536,{230,230,230});
    label("Move / tilt, then pause. Yellow dots = saved centers; corners = latest detection. Q / ESC = cancel.",571,{200,200,200});
    return display;
}
static void preview_self_test() {
    cv::namedWindow(window_name,cv::WINDOW_NORMAL);cv::resizeWindow(window_name,1440,540);
    cv::Mat frame(1080,3840,CV_8UC3,cv::Scalar(60,60,60));
    auto end=g_get_monotonic_time()+3000000;
    while(g_get_monotonic_time()<end) {
        cv::imshow(window_name,preview_image(frame,View{}, {},"Preview smoke test","Waiting for board","Waiting for board",false));
        if(cv::waitKey(30)==27) break;
    }
    cv::destroyAllWindows();std::cout<<"PREVIEW TEST PASS\n";
}
struct Detection {
    cv::Mat frame;
    View view;
    std::string reason[2];
    bool found=false;
};

static void calibrate(std::vector<View> all,cv::Size size,const fs::path &out) {
    Json::Value reversed_ids(Json::arrayValue);
    for(auto &v:all) if(align_pair(v)) reversed_ids.append(v.id);
    std::mt19937 rng(42);std::shuffle(all.begin(),all.end(),rng);
    std::vector<View> train,hold;
    for(size_t i=0;i<all.size();++i) (i%5==0?hold:train).push_back(all[i]);
    Json::Value rejected(Json::arrayValue);
    Json::Value report;
    report["accepted"]=false;report["model"]="pinhole";
    report["right_corner_reversed_ids"]=reversed_ids;
    report["initial_training_views"]=int(train.size());report["holdout_views"]=int(hold.size());
    report["minimum_training_views"]=int(min_training_views);
    report["max_training_view_rms_px"]=max_training_rms_px;
    report["note"]="Holdout excluded from BOTH intrinsic and stereo fitting. Threshold pass is not measured distance accuracy; verify diverse board tilts/coverage and real distances. Horizontal rig, pinhole model only.";
    auto abort_training=[&](const std::string &why) {
        report["training_views"]=int(train.size());report["rejected"]=rejected;
        report["failure_reason"]=why;save_json(out/"report.json",report);
        throw std::runtime_error(why+" Parameters NOT exported. See "+(out/"report.json").string());
    };
    if(train.size()<min_training_views || hold.empty())
        abort_training("Not enough training or holdout views.");
    Fit f;
    while(true) {
        f=fit_intrinsics(train,size);
        size_t worst_i=0;
        double worst=0;
        for(size_t i=0;i<train.size();++i) {
            const double err=mono_error(train[i],f,i);
            if(!std::isfinite(err)) abort_training("Non-finite training reprojection error.");
            if(err>worst) { worst=err;worst_i=i; }
        }
        report["worst_remaining_training_view_id"]=train[worst_i].id;
        report["worst_remaining_training_view_rms_px"]=worst;
        if(worst<=max_training_rms_px) break;
        if(train.size()==min_training_views)
            abort_training("Only "+std::to_string(train.size())
                +" training views remain and sample "+train[worst_i].id+" still exceeds the "
                +std::to_string(max_training_rms_px)+" px training-view limit.");
        // One bad view can bias intrinsics and make several good views look bad.
        // Refit after each removal before judging the rest. Never use holdout here.
        Json::Value j;j["id"]=train[worst_i].id;j["mono_rms_px"]=worst;rejected.append(j);
        train.erase(train.begin()+worst_i);
    }
    fit_stereo(train,size,f);
    double sum=0;Json::Value checks(Json::arrayValue);
    for(const auto &v:hold) {
        double err=vertical_error(v,f);sum+=err*err;
        Json::Value j;j["id"]=v.id;j["vertical_rms_px"]=err;checks.append(j);
    }
    double validation=std::sqrt(sum/hold.size()),baseline=cv::norm(f.t);
    bool ok=std::isfinite(f.stereo)&&std::isfinite(validation)&&f.stereo<=2.&&validation<=1.
        &&f.mono[0]<=2.&&f.mono[1]<=2.&&baseline>.001&&baseline<2.
        &&std::abs(f.t.at<double>(0))>.9*baseline;
    report["accepted"]=ok;report["training_views"]=int(train.size());
    report["left_rms_px"]=f.mono[0];report["right_rms_px"]=f.mono[1];
    report["stereo_rms_px"]=f.stereo;report["holdout_vertical_rms_px"]=validation;
    report["baseline_m"]=baseline;report["holdout"]=checks;report["rejected"]=rejected;
    save_json(out/"report.json",report);
    if(!ok) throw std::runtime_error(
        "Quality check failed; stereo training RMS="+std::to_string(f.stereo)
        +" px (limit 2.0), holdout vertical RMS="+std::to_string(validation)
        +" px (limit 1.0). Parameters NOT exported. See "+(out/"report.json").string());
    Json::Value cameras[2];
    for(int eye=0;eye<2;++eye) {
        auto &j=cameras[eye];j["model"]="pinhole";
        j["image_size"].append(size.width);j["image_size"].append(size.height);
        j["K"]=mat_json(f.k[eye]);j["D"]=mat_json(f.d[eye].reshape(1,1))[0];
        j["description"]="RTSP calibration; names denote image slots, not verified physical left/right.";
    }
    save_json(out/"front_left.json",cameras[0]);save_json(out/"front_right.json",cameras[1]);
    Json::Value ex;ex["schema_version"]=1;ex["model"]="pinhole";ex["units"]="m";
    ex["image_size"]=cameras[0]["image_size"];ex["swap_sides"]=false;
    ex["square_size_mm"]=30.;ex["inner_corners"].append(8);ex["inner_corners"].append(5);
    ex["convention"]="X_right = R_left_to_right * X_left + T_left_to_right_m; left/right refer to image slots";
    ex["R_left_to_right"]=mat_json(f.r);ex["T_left_to_right_m"]=mat_json(f.t.reshape(1,1))[0];
    ex["baseline_m"]=baseline;ex["left_camera"]=cameras[0];ex["right_camera"]=cameras[1];
    ex["validation"]=report;save_json(out/"extrinsics.json",ex);
    Json::Value rect;
    rect["R1"]=mat_json(f.r1);rect["R2"]=mat_json(f.r2);rect["P1"]=mat_json(f.p1);
    rect["P2"]=mat_json(f.p2);rect["Q"]=mat_json(f.q);
    rect["E"]=mat_json(f.e);rect["F"]=mat_json(f.f);save_json(out/"rectification.json",rect);
    // Visual check from a held-out frame, when available.
    auto check_path=out/"samples"/(hold.front().id+".jpg");
    auto src=fs::exists(check_path)?cv::imread(check_path.string()):cv::Mat();
    if(!src.empty()) {
        cv::Mat dst(src.size(),src.type());
        for(int eye=0;eye<2;++eye) {
            cv::Mat mx,my;
            cv::initUndistortRectifyMap(f.k[eye],f.d[eye],eye?f.r2:f.r1,eye?f.p2:f.p1,size,CV_32FC1,mx,my);
            cv::Rect roi(eye*size.width,0,size.width,size.height);
            cv::Mat target=dst(roi);cv::remap(src(roi),target,mx,my,cv::INTER_LINEAR);
        }
        for(int y=0;y<dst.rows;y+=60) cv::line(dst,{0,y},{dst.cols-1,y},{0,255,0},1);
        cv::imwrite((out/"rectified_check.jpg").string(),dst);
    }
    save_parameter_doc(out,ex);
    std::cout<<"SUCCESS: "<<out<<"\n参数文档："<<(out/"STEREO_CALIBRATION_PARAMETERS.md").string()
        <<"\nbaseline="<<baseline<<" m, stereo RMS="<<f.stereo
        <<" px, holdout vertical RMS="<<validation<<" px\n";
}
static void self_test(const fs::path &out) {
    cv::Mat checker(800,1100,CV_8UC3,cv::Scalar(180,180,180));
    for(int y=0;y<6;++y) for(int x=0;x<9;++x)
        cv::rectangle(checker,cv::Rect(100+x*90,100+y*90,90,90),
                      (x+y)%2?cv::Scalar(255,255,255):cv::Scalar(0,0,0),cv::FILLED);
    std::vector<cv::Point2f> detected;
    if(!detect(checker,detected)||detected.size()!=40) throw std::runtime_error("Checkerboard detection test failed");
    cv::Mat tiny;cv::resize(checker,tiny,cv::Size(110,80));
    cv::Mat canvas(1080,1920,CV_8UC3,cv::Scalar(180,180,180));tiny.copyTo(canvas(cv::Rect(100,100,110,80)));
    if(detect(canvas,detected)) throw std::runtime_error("Small board should be rejected");
    std::string why;
    if(detect(canvas,detected,&why) || why=="OK") throw std::runtime_error("Detection reason test failed");
    cv::Mat demo(1080,3840,CV_8UC3,cv::Scalar(80,80,80));
    auto image=preview_image(demo,View{}, {},"Test status","Board missing","OK",false);
    if(image.cols!=1600 || image.rows!=600) throw std::runtime_error("Preview layout test failed");
    cv::imwrite((out/"preview_test.jpg").string(),image);
    cv::Size size(1920,1080);std::vector<View> views;
    cv::Mat k=(cv::Mat_<double>(3,3)<<1000,0,960,0,1000,540,0,0,1);
    cv::Mat d=(cv::Mat_<double>(1,5)<<-.12,.02,.001,-.001,0);
    for(int i=0;i<35;++i) {
        View v;v.id=std::to_string(i);
        cv::Mat r=(cv::Mat_<double>(3,1)<<.35*std::sin(i*.7),.4*std::cos(i*.5),.1*std::sin(i));
        cv::Mat t=(cv::Mat_<double>(3,1)<<-.2+.07*(i%5),-.15+.06*(i%4),.65+.11*(i%7));
        cv::projectPoints(object_points(),r,t,k,d,v.l);t.at<double>(0)-=.06;
        cv::projectPoints(object_points(),r,t,k,d,v.r);
        if(i==6 || i==17) std::reverse(v.r.begin(),v.r.end());
        views.push_back(v);
    }
    const auto &stationary=views.front();
    auto slight_drift=stationary;
    for(auto &p:slight_drift.r) p.y+=4;
    auto moved=slight_drift;
    for(auto &p:moved.r) p.y+=8;
    auto flipped=moved;
    std::reverse(flipped.l.begin(),flipped.l.end());
    std::reverse(flipped.r.begin(),flipped.r.end());
    SteadyPose steady;
    if(steady.update(stationary,1000000) || !steady.update(slight_drift,2000000)
        || steady.update(moved,3000000) || !steady.update(flipped,4000000)
        || steady.update(flipped,8000000))
        throw std::runtime_error("Steady pose gate test failed");
    steady.reset();
    if(steady.update(flipped,9000000))
        throw std::runtime_error("Steady pose gate did not reset");
    calibrate(views,size,out);
    Json::Value ex;std::ifstream in(out/"extrinsics.json");in>>ex;
    if(std::abs(ex["baseline_m"].asDouble()-.06)>.0001) throw std::runtime_error("Synthetic baseline mismatch");
    if(ex["validation"]["right_corner_reversed_ids"].size()!=2) throw std::runtime_error("Reversed correspondence regression failed");
    std::cout<<"SELF TEST PASS (including reversed stereo corner order)\n";
}
static void recalibrate_saved(const fs::path &source,const fs::path &out) {
    if(fs::exists(out)) throw std::runtime_error("Output already exists; use a new directory");
    Json::Value observations;
    std::ifstream in(source/"observations.json");
    if(!in || !(in>>observations) || !observations.isArray() || observations.size()<20)
        throw std::runtime_error("Need at least 20 saved observation pairs");
    std::vector<View> views;
    for(const auto &obs:observations) {
        View v;v.id=obs["id"].asString();
        if(v.id.empty() || v.id.find_first_not_of("0123456789")!=std::string::npos)
            throw std::runtime_error("Invalid sample id");
        for(int eye=0;eye<2;++eye) {
            const auto &pts=obs[eye?"right":"left"];
            if(!pts.isArray() || pts.size()!=40) throw std::runtime_error("Invalid saved grid");
            for(const auto &pt:pts) {
                if(!pt.isArray() || pt.size()!=2 || !pt[0].isNumeric() || !pt[1].isNumeric() ||
                   !std::isfinite(pt[0].asDouble()) || !std::isfinite(pt[1].asDouble()))
                    throw std::runtime_error("Invalid saved point");
                (eye?v.r:v.l).emplace_back(pt[0].asFloat(),pt[1].asFloat());
            }
        }
        views.push_back(v);
    }
    auto first=cv::imread((source/"samples"/(views.front().id+".jpg")).string());
    if(first.cols!=3840 || first.rows!=1080) throw std::runtime_error("Saved samples must be 3840x1080");
    fs::create_directories(out/"samples");
    for(const auto &v:views)
        fs::copy_file(source/"samples"/(v.id+".jpg"),out/"samples"/(v.id+".jpg"));
    save_json(out/"observations.json",observations);
    Json::Value provenance;provenance["source_directory"]=fs::absolute(source).string();
    provenance["board_squares"].append(9);provenance["board_squares"].append(6);
    provenance["square_size_mm"]=30;provenance["operation"]="Offline recompute with relative stereo grid orientation alignment";
    save_json(out/"recalibration_source.json",provenance);
    std::cout<<"Recomputing "<<views.size()<<" saved pairs; originals unchanged...\n"<<std::flush;
    calibrate(views,cv::Size(1920,1080),out);
}

int main(int argc,char **argv) {
    gst_init(&argc,&argv);cv::setNumThreads(2);
    GstElement *pipeline=nullptr;GstElement *sink=nullptr;GstBus *bus=nullptr;
    try {
        if(argc==4 && std::string(argv[1])=="--recalibrate") {recalibrate_saved(argv[2],argv[3]);return 0;}
        if(argc==2 && std::string(argv[1])=="--preview-test") {preview_self_test();return 0;}
        if(argc==3 && std::string(argv[1])=="--self-test") {
            fs::create_directories(argv[2]);self_test(argv[2]);return 0;
        }
        if(argc!=3) throw std::runtime_error("Usage: stereo-calibrate RTSP_URL NEW_OUTPUT_DIR; board=9x6 squares, 30mm, horizontal pinhole rig");
        const bool preview=preview_enabled();
        if(preview) {
            cv::namedWindow(window_name,cv::WINDOW_NORMAL);cv::resizeWindow(window_name,1440,540);
            cv::Mat waiting(1080,3840,CV_8UC3,cv::Scalar(40,40,40));
            cv::imshow(window_name,preview_image(waiting,View{}, {},"Connecting to RTSP...","Waiting for video","Waiting for video",false));
            cv::waitKey(1);
        } else std::cout<<"Preview disabled (no desktop display or STEREO_CALIBRATION_HEADLESS=1).\n";
        fs::path out=argv[2];
        if(fs::exists(out)) throw std::runtime_error("Output already exists; use a new directory");
        fs::create_directories(out/"samples");
        std::string launch="rtspsrc name=source protocols=tcp latency=150 tcp-timeout=5000000 ! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! video/x-raw,format=BGR ! appsink name=frames sync=false max-buffers=1 drop=true";
        GError *error=nullptr;pipeline=gst_parse_launch(launch.c_str(),&error);
        if(error) {std::string msg=error->message;g_error_free(error);throw std::runtime_error(msg);}
        if(!pipeline) throw std::runtime_error("Could not create pipeline");
        auto *source=gst_bin_get_by_name(GST_BIN(pipeline),"source");
        g_object_set(source,"location",argv[1],nullptr);gst_object_unref(source);
        sink=gst_bin_get_by_name(GST_BIN(pipeline),"frames");bus=gst_element_get_bus(pipeline);
        signal(SIGINT,stop);signal(SIGTERM,stop);
        if(gst_element_set_state(pipeline,GST_STATE_PLAYING)==GST_STATE_CHANGE_FAILURE) throw std::runtime_error("Could not start RTSP");
        std::vector<View> views;cv::Size size;
        auto start=g_get_monotonic_time(),last=start,last_attempt=start-1000000;
        Json::Value observations(Json::arrayValue);
        std::future<Detection> pending;
        View shown_corners;
        SteadyPose steady;
        std::string status="Waiting for board",reasons[2]={"Waiting for board","Waiting for board"};
        gint64 detected_at=0,painted_at=0;
        std::cout<<"9x6 squares / 8x5 inner corners / 30 mm. Collecting 30 distinct pairs (timeout 10 min).\n"
                 <<"Move board across BOTH views, near/far and with different tilts; hold still at each pose until Accepted. Ctrl+C aborts.\n"<<std::flush;
        while(views.size()<30 && !stopped && g_get_monotonic_time()-start<600000000) {
            GstMessage *msg=gst_bus_pop_filtered(bus,static_cast<GstMessageType>(GST_MESSAGE_ERROR|GST_MESSAGE_EOS));
            if(msg) {
                std::string why="RTSP EOS";
                if(GST_MESSAGE_TYPE(msg)==GST_MESSAGE_ERROR) {
                    GError *err=nullptr;gchar *dbg=nullptr;gst_message_parse_error(msg,&err,&dbg);
                    if(err) why=err->message;
                    g_clear_error(&err);g_free(dbg);
                }
                gst_message_unref(msg);throw std::runtime_error(why);
            }
            if(preview) {
                const int key=cv::waitKey(1)&255;
                if(key==27 || key=='q' || key=='Q' || cvGetWindowHandle(window_name)==nullptr) {
                    stopped=1;break;
                }
            }
            if(pending.valid() && pending.wait_for(std::chrono::milliseconds(0))==std::future_status::ready) {
                auto result=pending.get();auto &v=result.view;
                shown_corners=v;reasons[0]=result.reason[0];reasons[1]=result.reason[1];
                detected_at=g_get_monotonic_time();
                bool fresh=result.found;
                if(result.found) {
                    align_pair(v);
                    const double min_motion=.025*std::hypot(size.width,size.height);
                    for(const auto &old:views) if(pose_delta(v,old).mean_px<min_motion) {fresh=false;break;}
                }
                if(!result.found) {
                    steady.reset();status="Adjust board - see LEFT / RIGHT reason below";
                } else if(!fresh) {
                    steady.reset();status="Similar pose - change position / distance / tilt";
                } else if(!steady.update(v,last_attempt)) {
                    status="Hold camera and board still - waiting for stable pose";
                } else {
                    steady.reset();
                    v.id=std::to_string(views.size());
                    if(!cv::imwrite((out/"samples"/(v.id+".jpg")).string(),result.frame)) throw std::runtime_error("Sample write failed");
                    Json::Value obs;obs["id"]=v.id;
                    for(int eye=0;eye<2;++eye) for(const auto &p:eye?v.r:v.l) {
                        Json::Value pt(Json::arrayValue);pt.append(p.x);pt.append(p.y);obs[eye?"right":"left"].append(pt);
                    }
                    observations.append(obs);save_json(out/"observations.json",observations);
                    views.push_back(v);status="ACCEPTED - move to next pose";
                }
                std::cout<<"["<<views.size()<<"/30] "<<status<<" | L: "<<reasons[0]<<" | R: "<<reasons[1]<<'\n'<<std::flush;
                if(views.size()>=30) break;
            }
            GstSample *sample=gst_app_sink_try_pull_sample(GST_APP_SINK(sink),30*GST_MSECOND);
            if(!sample) {
                if(g_get_monotonic_time()-last>15000000) throw std::runtime_error("No decoded frame for 15 seconds");
                continue;
            }
            last=g_get_monotonic_time();
            GstCaps *caps=gst_sample_get_caps(sample);const auto *s=gst_caps_get_structure(caps,0);
            int w=0,h=0;gst_structure_get_int(s,"width",&w);gst_structure_get_int(s,"height",&h);
            if(w!=3840||h!=1080) {gst_sample_unref(sample);throw std::runtime_error("Expected raw SBS 3840x1080; refusing implicit resize/crop");}
            size=cv::Size(w/2,h);
            GstMapInfo map;auto *buf=gst_sample_get_buffer(sample);
            if(!gst_buffer_map(buf,&map,GST_MAP_READ)) {gst_sample_unref(sample);throw std::runtime_error("Buffer map failed");}
            // 3840 BGR rows are naturally 4-byte aligned.
            cv::Mat frame=cv::Mat(h,w,CV_8UC3,map.data).clone();gst_buffer_unmap(buf,&map);gst_sample_unref(sample);
            if(preview && last-painted_at>=66666) {
                cv::imshow(window_name,preview_image(frame,shown_corners,views,status,reasons[0],reasons[1],
                    detected_at && last-detected_at<500000));
                painted_at=last;
            }
            if(!pending.valid() && last-last_attempt>=1000000) {
                last_attempt=last;
                pending=std::async(std::launch::async,[frame,size]() {
                    Detection result;result.frame=frame;
                    bool left=detect(frame(cv::Rect(0,0,size.width,size.height)),result.view.l,&result.reason[0]);
                    bool right=detect(frame(cv::Rect(size.width,0,size.width,size.height)),result.view.r,&result.reason[1]);
                    result.found=left&&right;return result;
                });
            }
        }
        gst_element_set_state(pipeline,GST_STATE_NULL);
        if(preview) cv::destroyAllWindows();
        if(stopped) throw std::runtime_error("Cancelled; samples saved, no parameters exported");
        if(views.size()<30) throw std::runtime_error("Capture timed out before 30 distinct pairs; no parameters exported");
        std::cout<<"Computing calibration and independent holdout validation...\n"<<std::flush;
        calibrate(views,size,out);
        gst_object_unref(bus);gst_object_unref(sink);gst_object_unref(pipeline);return 0;
    } catch(const std::exception &e) {
        if(pipeline) gst_element_set_state(pipeline,GST_STATE_NULL);
        if(bus) gst_object_unref(bus);
        if(sink) gst_object_unref(sink);
        if(pipeline) gst_object_unref(pipeline);
        try { cv::destroyAllWindows(); } catch(...) {}
        std::cerr<<"ERROR: "<<e.what()<<'\n';return 1;
    }
}
