#include "common/idle_wait.hpp"
#include "io/visual_publisher.hpp"

using namespace std;

/** @brief 发布 camera_init → aft_mapped 的当前估计位姿 */
void VisualPublisher::pubOdomFunc(ImuState & xc)
{
  const double stamp = xc.t > 0.0 ? xc.t : nowSec();
  publishTf(xc.R, xc.p, stamp);
  publishOdometry(xc);
  appendPath(xc);
}

void VisualPublisher::pubLocaltraj(PLV(3) & pwld,
                                   double jour,
                                   ImuState & x_curr_,
                                   int cur_session,
                                   pcl::PointCloud<PointType> & pcl_path_)
{
  pubOdomFunc(x_curr_);
  pcl::PointCloud<PointType> pcl_send;
  pcl_send.reserve(pwld.size());
  for (Eigen::Vector3d & pw : pwld)
  {
    Eigen::Vector3d pvec = pw;
    PointType ap;
    ap.x = pvec.x();
    ap.y = pvec.y();
    ap.z = pvec.z();
    pcl_send.push_back(ap);
  }
  pubPlFunc(pcl_send, CloudId::Scan);

  Eigen::Vector3d pcurr = x_curr_.p;

  PointType ap;
  ap.x = pcurr[0];
  ap.y = pcurr[1];
  ap.z = pcurr[2];
  ap.curvature = jour;
  ap.intensity = cur_session;
  pcl_path_.push_back(ap);
  pubPlFunc(pcl_path_, CloudId::CurrPath);
}

void VisualPublisher::pubLocalmap(int mgsize,
                                  int cur_session,
                                  vector<PVecPtr> & pvec_buf_,
                                  vector<ImuState> & x_buf_,
                                  pcl::PointCloud<PointType> & pcl_path_,
                                  int win_base_,
                                  int win_count_)
{
  pcl::PointCloud<PointType> pcl_send;
  for (int i = 0; i < mgsize; i++)
  {
    for (int j = 0; j < pvec_buf_[i]->size(); j += 3)
    {
      PointVar & pv = pvec_buf_[i]->at(j);
      Eigen::Vector3d pvec = x_buf_[i].R * pv.pnt + x_buf_[i].p;
      PointType ap;
      ap.x = pvec[0];
      ap.y = pvec[1];
      ap.z = pvec[2];
      ap.intensity = cur_session;
      pcl_send.push_back(ap);
    }
  }

  for (int i = 0; i < win_count_; i++)
  {
    Eigen::Vector3d pcurr = x_buf_[i].p;
    pcl_path_[i + win_base_].x = pcurr[0];
    pcl_path_[i + win_base_].y = pcurr[1];
    pcl_path_[i + win_base_].z = pcurr[2];
  }

  pubPlFunc(pcl_path_, CloudId::CurrPath);
  pubPlFunc(pcl_send, CloudId::Cmap);
}

void VisualPublisher::pubGlobalPath(vector<ScanPoseList *> & relc_bl_buf,
                                    CloudId pub_relc,
                                    vector<int> & ids)
{
  pcl::PointCloud<pcl::PointXYZI> pl;
  pcl::PointXYZI pp;
  int idsize = ids.size();

  for (int i = 0; i < idsize; i++)
  {
    pp.intensity = ids[i];
    for (ScanPosePtr & bl : *(relc_bl_buf[ids[i]]))
    {
      pp.x = bl->x.p[0];
      pp.y = bl->x.p[1];
      pp.z = bl->x.p[2];
      pl.push_back(pp);
    }
  }
  pubPlFunc(pl, pub_relc);
}

void VisualPublisher::pubGlobalmap(vector<KeyframeList *> & relc_submaps,
                                   vector<int> & ids,
                                   CloudId pub)
{
  pcl::PointCloud<pcl::PointXYZI> pl;
  pubPlFunc(pl, pub);
  pcl::PointXYZI pp;

  uint interval_size = 5e6;
  uint psize = 0;
  for (int id : ids)
  {
    KeyframeList & smps = *(relc_submaps[id]);
    for (int i = 0; i < smps.size(); i++)
      psize += smps[i]->plptr->size();
  }
  int jump = psize / (10 * interval_size) + 1;

  for (int id : ids)
  {
    pp.intensity = id;
    KeyframeList & smps = *(relc_submaps[id]);
    for (int i = 0; i < smps.size(); i++)
    {
      ImuState xx = smps[i]->x0;
      for (int j = 0; j < smps[i]->plptr->size(); j += jump)
      // for(int j=0; j<smps[i]->plptr->size(); j+=1)
      {
        PointType & ap = smps[i]->plptr->points[j];
        Eigen::Vector3d vv(ap.x, ap.y, ap.z);
        vv = xx.R * vv + xx.p;
        pp.x = vv[0];
        pp.y = vv[1];
        pp.z = vv[2];
        pl.push_back(pp);
      }

      if (pl.size() > interval_size)
      {
        pubPlFunc(pl, pub);
        idleWaitMs(50);
        pl.clear();
      }
    }
  }
  pubPlFunc(pl, pub);
}
