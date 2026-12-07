#pragma once
#include "curve_follow.hpp"
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <functional>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>

class DiagnosticRecording {
    using Job=std::function<void()>;
    using StateWriter=std::function<void(FILE*)>;
    std::string prefix_;
    FILE* trace_=nullptr;
    bool model_saved_=false;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<Job> queue_;
    Job failure_;
    bool closing_=false;
    std::atomic<bool> failed_{false};
    unsigned skipped_images_=0,skipped_rows_=0;
    std::thread worker_;
    static FILE* create(const std::string& path) {
        // World-readable so the PC can download recordings as qnxuser when the
        // program itself was launched as root.
        int fd=open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL,0644);
        if(fd>=0)fchmod(fd,0644);
        if(fd<0)throw std::runtime_error("Cannot create diagnostic recording: "+path+": "+std::strerror(errno));
        FILE* file=fdopen(fd,"wb");
        if(!file){close(fd);throw std::runtime_error("Cannot open diagnostic stream");}
        return file;
    }
    // 2026-12-07: recordings in /tmp survive a reboot, and after a reboot the
    // process numbers start low again, so a new run got the number of an old one
    // ("/tmp/lane_run_1028113.csv: File exists") and could not start. The number
    // is now the process id, raised past every number already used in the folder
    // by a CSV or an image of an old recording (the old files are left alone).
    static long free_id(const std::string& requested) {
        const auto slash=requested.rfind('/');
        const std::string folder=slash==std::string::npos?".":slash==0?"/":requested.substr(0,slash);
        const std::string base=(slash==std::string::npos?requested:requested.substr(slash+1))+"_";
        std::set<long> used;
        if(DIR* dir=opendir(folder.c_str())){
            while(dirent* entry=readdir(dir)){
                const std::string name=entry->d_name;
                if(name.compare(0,base.size(),base)!=0)continue;
                std::size_t end=base.size();
                while(end<name.size()&&name[end]>='0'&&name[end]<='9')++end;
                if(end==base.size()||end-base.size()>15)continue;
                if(end<name.size()&&name[end]!='.'&&name[end]!='_')continue;
                used.insert(std::stol(name.substr(base.size(),end-base.size())));
            }
            closedir(dir);
        }
        long id=getpid();
        while(used.count(id))++id;
        return id;
    }
    static void image(const cv::Mat& bgr,const std::string& path,bool exclusive=true) {
        if(bgr.empty())return;
        cv::Mat rgb;cv::cvtColor(bgr,rgb,cv::COLOR_BGR2RGB);
        FILE* file=exclusive?create(path):std::fopen(path.c_str(),"wb");
        if(!file){if(exclusive)throw std::runtime_error("Cannot open diagnostic image");return;}
        bool good=std::fprintf(file,"P6\n%d %d\n255\n",rgb.cols,rgb.rows)>0;
        good=std::fwrite(rgb.data,1,rgb.total()*3,file)==rgb.total()*3&&good;
        good=std::fclose(file)==0&&good;
        if(!good&&exclusive)throw std::runtime_error("Cannot finish diagnostic image: "+path);
    }
    void run() {
        try {
            for(;;){
                Job job;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    ready_.wait(lock,[this]{return closing_||failure_||!queue_.empty();});
                    if(failure_)job=std::exchange(failure_,{});
                    else if(!queue_.empty()){job=std::move(queue_.front());queue_.pop_front();}
                    else return;
                }
                job();
            }
        } catch(const std::exception& error){
            failed_=true;
            std::fprintf(stderr,"Lane recording failed: %s\n",error.what());
        }
    }
public:
    struct EvidenceFrame { cv::Mat image; std::string row; };
    DiagnosticRecording() {
        const char* requested=std::getenv("LANE_RECORD_PREFIX");
        if(requested&&*requested){
            const long pid=getpid(),id=free_id(requested);
            prefix_=std::string(requested)+"_"+std::to_string(id);
            trace_=create(prefix_+".csv");
            if(id!=pid)std::fprintf(stderr,"Recording number %ld already used in %s; using %ld.\n",pid,requested,id);
            std::fputs("frame,received_ms,fresh,reason,mode,matches,target_x,target_z,kappa,left_pwm,right_pwm,predicted,d,phi,confidence,speed_fraction,steering_gain,a,horizon,white_side,white_width,yellow_width,white_span,yellow_span,frame_age_start_ms,vision_ms,frame_age_decision_ms,motor_sent,kappa_ff,kappa_trim,boundary_path,ultrasonic_cm,lane_width,yellow_clearance,kappa_guard,ff_held,ff_path,aim_rejected,early_slow,ff_full,bp_chain,bp_points,bp_arc,bp_end_x,bp_end_z,bp_alt_x,bp_alt_z,bp_last_x,bp_last_z\n",trace_);
            std::fprintf(stderr,"Lane recording prefix: %s\n",prefix_.c_str());
        }
        try {worker_=std::thread([this]{run();});}
        catch(...){if(trace_)std::fclose(trace_);throw;}
    }
    DiagnosticRecording(const DiagnosticRecording&)=delete;
    DiagnosticRecording& operator=(const DiagnosticRecording&)=delete;
    ~DiagnosticRecording(){
        finish();
        if(trace_)std::fclose(trace_);
    }
    bool finish(){
        if(!worker_.joinable())return !failed_;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closing_=true;
        }
        ready_.notify_one();
        worker_.join();
        if(skipped_images_||skipped_rows_)
            std::fprintf(stderr,"Recording queue skipped %u image sets and %u CSV rows.\n",skipped_images_,skipped_rows_);
        return !failed_;
    }
    bool enabled()const{return trace_!=nullptr;}
    void check()const {if(failed_)throw std::runtime_error("Asynchronous lane recording failed");}
    void write(unsigned sequence,const cv::Mat& raw,const cv::Mat& annotated,
               std::string row,const curve::Command& command,const curve::Follower& follower,
               double age_start,double vision_ms,double age_decision,bool sent,double ultrasonic_cm=-1) {
        if(!trace_)return;
        const StateWriter state=follower.state_writer();
        if(!row.empty()&&row.back()=='\n')row.pop_back();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if(queue_.size()>=64){++skipped_rows_;++skipped_images_;return;}
            const bool keep_image=queue_.size()<4&&!failure_;
            if(!keep_image)++skipped_images_;
            queue_.push_back([this,sequence,row=std::move(row),state,model=command.model,
                white_span=command.white_span,yellow_span=command.yellow_span,kappa_ff=command.kappa_ff,kappa_trim=command.kappa_trim,boundary_path=command.boundary_path,
                lane_width=command.lane_width,yellow_clearance=command.yellow_clearance,kappa_guard=command.kappa_guard,ff_held=command.ff_held,ff_path=command.ff_path,aim_rejected=command.aim_rejected,early_slow=command.early_slow,ff_full=command.ff_full,bp_chain=command.bp_chain,bp_points=command.bp_points,bp_arc=command.bp_arc,bp_end=command.bp_end,bp_alt=command.bp_alt,bp_last=command.bp_last,
                raw=keep_image?raw:cv::Mat{},annotated=keep_image?annotated:cv::Mat{},
                age_start,vision_ms,age_decision,sent,ultrasonic_cm] {
                if(std::fprintf(trace_,"%s,%.12g,%.12g,%d,%.12g,%.12g,%.8g,%.8g,%.3f,%.3f,%.3f,%d,%.6f,%.6f,%d,%.1f,%.4f,%.4f,%.6f,%d,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                    row.c_str(),model.a,model.horizon,model.white_side,model.white_width,model.yellow_width,
                    white_span,yellow_span,age_start,vision_ms,age_decision,int(sent),kappa_ff,kappa_trim,int(boundary_path),ultrasonic_cm,
                    lane_width,yellow_clearance,kappa_guard,int(ff_held),int(ff_path),int(aim_rejected),int(early_slow),int(ff_full),bp_chain,bp_points,bp_arc,bp_end.x,bp_end.y,bp_alt.x,bp_alt.y,bp_last.x,bp_last.y)<0||std::fflush(trace_)!=0)
                    throw std::runtime_error("Cannot save diagnostic trace");
                if(model.valid&&!model_saved_){
                    FILE* file=create(prefix_+"_state.json");
                    state(file);
                    bool good=!std::ferror(file);good=std::fclose(file)==0&&good;
                    if(!good)throw std::runtime_error("Cannot save diagnostic model");
                    model_saved_=true;
                }
                const std::string stem=prefix_+"_"+std::to_string(sequence);
                image(raw,stem+"_raw.ppm");
                image(annotated,stem+"_view.ppm");
            });
        }
        ready_.notify_one();
    }
    void preview(const cv::Mat& raw,const cv::Mat& annotated) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if(queue_.size()>=4){++skipped_images_;return;}
            queue_.push_back([raw,annotated] {
                image(raw,"/tmp/lane_raw.ppm",false);
                image(annotated,"/tmp/lane_diagnostic.ppm",false);
            });
        }
        ready_.notify_one();
    }
    void failure(const cv::Mat& last_good,const cv::Mat& raw,const std::deque<EvidenceFrame>& history,
                 const curve::Follower& follower) {
        const StateWriter state=follower.state_writer();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            failure_=[last_good,raw,history,state] {
                image(last_good,"/tmp/lane_last_good.ppm",false);
                image(raw,"/tmp/lane_failure.ppm",false);
                if(FILE* file=std::fopen("/tmp/lane_failure_state.json","w")){state(file);std::fclose(file);}
                if(FILE* csv=std::fopen("/tmp/lane_trace.csv","w")){
                    std::fputs("frame,received_ms,fresh,reason,mode,matches,target_x,target_z,kappa,left_pwm,right_pwm,predicted,d,phi,confidence,speed_fraction,steering_gain\n",csv);
                    size_t index=0;
                    for(const auto& entry:history){
                        std::fputs(entry.row.c_str(),csv);
                        char filename[80];
                        std::snprintf(filename,sizeof(filename),"/tmp/lane_history_%02zu.ppm",index++);
                        image(entry.image,filename,false);
                    }
                    std::fclose(csv);
                }
                std::puts("Saved failure frames, /tmp/lane_failure_state.json, /tmp/lane_trace.csv and frame history.");
            };
        }
        ready_.notify_one();
    }
};
