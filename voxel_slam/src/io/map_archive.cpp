#include <fstream>
#include <iomanip>

#include <pcl/io/pcd_io.h>

#include "io/map_archive.hpp"
#include "io/visual_publisher.hpp"
#include "loop/loop_utilities.hpp"

using namespace std;

void MapArchive::savePcd(PVecPtr pptr, ImuState & xx, int count, const string & savename)
{
  pcl::PointCloud<pcl::PointXYZI> pl_save;
  for (PointVar & pw : *pptr)
  {
    pcl::PointXYZI ap;
    ap.x = pw.pnt[0];
    ap.y = pw.pnt[1];
    ap.z = pw.pnt[2];
    pl_save.push_back(ap);
  }
  string pcdname = savename + "/" + to_string(count) + ".pcd";
  pcl::io::savePCDFileBinary(pcdname, pl_save);
}

void MapArchive::savePose(ScanPoseList & bbuf, string & fname, string posename, string & savepath_)
{
  if (bbuf.size() < 100)
    return;
  int topsize = bbuf.size();

  // 逐行写：时间、位置、四元数、速度、陀螺/加计偏置、重力、v6 噪声
  ofstream posfile(savepath_ + fname + posename);
  for (int i = 0; i < topsize; i++)
  {
    ImuState & xx = bbuf[i]->x;
    Eigen::Quaterniond qq(xx.R);
    posfile << fixed << setprecision(6) << xx.t << " ";
    posfile << setprecision(7) << xx.p[0] << " " << xx.p[1] << " " << xx.p[2] << " ";
    posfile << qq.x() << " " << qq.y() << " " << qq.z() << " " << qq.w();
    posfile << " " << xx.v[0] << " " << xx.v[1] << " " << xx.v[2];
    posfile << " " << xx.bg[0] << " " << xx.bg[1] << " " << xx.bg[2];
    posfile << " " << xx.ba[0] << " " << xx.ba[1] << " " << xx.ba[2];
    posfile << " " << xx.g[0] << " " << xx.g[1] << " " << xx.g[2];
    for (int j = 0; j < 6; j++)
      posfile << " " << bbuf[i]->v6[j];
    posfile << endl;
  }
  posfile.close();
}

void MapArchive::pgoEdgesIo(PgoEdges & edges,
                            vector<string> & fnames,
                            int io,
                            string & savepath_,
                            string & bagname_)
{
  static vector<string> seq_absent;
  Eigen::Matrix<double, 6, 1> v6_init;
  v6_init << 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6;
  if (io == 0)  // read
  {
    // 读：按会话名匹配并归一化边方向
    ifstream infile(savepath_ + "edge.txt");
    string lineStr, str;
    vector<string> sts;
    while (getline(infile, lineStr))
    {
      sts.clear();
      stringstream ss(lineStr);
      while (ss >> str)
        sts.push_back(str);

      int mp[2] = {-1, -1};
      for (int i = 0; i < 2; i++)
        for (int j = 0; j < fnames.size(); j++)
          if (sts[i] == fnames[j])
          {
            mp[i] = j;
            break;
          }

      if (mp[0] != -1 && mp[1] != -1)
      {
        int id1 = stoi(sts[2]);
        int id2 = stoi(sts[3]);
        Eigen::Vector3d v3;
        v3 << stod(sts[4]), stod(sts[5]), stod(sts[6]);
        Eigen::Quaterniond qq(stod(sts[10]), stod(sts[7]), stod(sts[8]), stod(sts[9]));
        Eigen::Matrix3d rot(qq.matrix());
        if (mp[0] <= mp[1])
          edges.push(mp[0], mp[1], id1, id2, rot, v3, v6_init);
        else
        {
          v3 = -rot.transpose() * v3;
          rot = qq.matrix().transpose();
          edges.push(mp[1], mp[0], id2, id1, rot, v3, v6_init);
        }
      }
      else
      {
        if (sts[0] != bagname_ && sts[1] != bagname_)
          seq_absent.push_back(lineStr);
      }
    }
  }
  else  // write
  {
    // 写：保留无关会话边 + 当前 edges
    ofstream outfile(savepath_ + "edge.txt");
    for (string & str : seq_absent)
      outfile << str << endl;

    for (PgoEdge & edge : edges.edges)
    {
      for (int i = 0; i < edge.rots.size(); i++)
      {
        outfile << fnames[edge.m1] << " ";
        outfile << fnames[edge.m2] << " ";
        outfile << edge.ids1[i] << " ";
        outfile << edge.ids2[i] << " ";
        Eigen::Vector3d v(edge.tras[i]);
        outfile << setprecision(7) << v[0] << " " << v[1] << " " << v[2] << " ";
        Eigen::Quaterniond qq(edge.rots[i]);
        outfile << qq.x() << " " << qq.y() << " " << qq.z() << " " << qq.w() << endl;
      }
    }
    outfile.close();
  }
}

void MapArchive::previousMapNames(const string & previous_map,
                                  vector<string> & fnames,
                                  vector<double> & juds)
{
  string premap = previous_map;
  premap.erase(remove_if(premap.begin(), premap.end(), ::isspace), premap.end());
  stringstream ss(premap);
  string str;
  while (getline(ss, str, ','))
  {
    stringstream ss2(str);
    vector<string> strs;
    while (getline(ss2, str, ':'))
      strs.push_back(str);

    if (strs.size() != 2)
    {
      printf("previous map name wrong\n");
      return;
    }

    if (strs[0][0] != '#')
    {
      fnames.push_back(strs[0]);
      juds.push_back(stod(strs[1]));
    }
  }
}

/** @brief 加载历史会话地图、重建关键帧，并生成 STD 描述子库 */
void MapArchive::previousMapRead(vector<unique_ptr<StdManager>> & std_managers,
                                 vector<ScanPoseList *> & multimap_scan_poses_,
                                 vector<KeyframeList *> & multimap_keyframes_,
                                 ConfigSetting & config_setting,
                                 PgoEdges & edges,
                                 int acsize,
                                 int mgsize,
                                 vector<string> & fnames,
                                 vector<double> & juds,
                                 string & savepath_,
                                 int win_size_)
{
  for (int fn = 0; fn < fnames.size() && slamOk(); fn++)
  {
    string fname = savepath_ + fnames[fn];
    ScanPoseList * bl_tem = new ScanPoseList();
    KeyframeList * keyframes_tem = new KeyframeList();
    auto std_manager = std::make_unique<StdManager>(config_setting);
    StdManager * std_manager_raw = std_manager.get();

    std_managers.push_back(std::move(std_manager));
    multimap_scan_poses_.push_back(bl_tem);
    multimap_keyframes_.push_back(keyframes_tem);
    readLidarstate(fname + "/alidarState.txt", *bl_tem);

    cout << "Reading " << fname << ": " << bl_tem->size() << " scans." << "\n";
    deque<pcl::PointCloud<pcl::PointXYZI>::Ptr> plbuf;
    deque<ImuState> xxbuf;
    pcl::PointCloud<PointType> pl_lc;
    pcl::PointCloud<pcl::PointXYZI>::Ptr pl_btc(new pcl::PointCloud<pcl::PointXYZI>());

    for (int i = 0; i < bl_tem->size() && slamOk(); i++)
    {
      ImuState & xc = bl_tem->at(i)->x;
      string pcdname = fname + "/" + to_string(i) + ".pcd";
      pcl::PointCloud<pcl::PointXYZI>::Ptr pl_tem(new pcl::PointCloud<pcl::PointXYZI>());
      pcl::io::loadPCDFile(pcdname, *pl_tem);

      xxbuf.push_back(xc);
      plbuf.push_back(pl_tem);

      if (xxbuf.size() < win_size_)
        continue;

      pl_lc.clear();
      auto smp = std::make_unique<Keyframe>(xc);
      smp->id = i;
      PointType pt;
      for (int j = 0; j < win_size_; j++)
      {
        Eigen::Vector3d delta_p = xc.R.transpose() * (xxbuf[j].p - xc.p);
        Eigen::Matrix3d delta_R = xc.R.transpose() * xxbuf[j].R;

        for (pcl::PointXYZI pp : plbuf[j]->points)
        {
          Eigen::Vector3d v3(pp.x, pp.y, pp.z);
          v3 = delta_R * v3 + delta_p;
          pt.x = v3[0];
          pt.y = v3[1];
          pt.z = v3[2];
          pl_lc.push_back(pt);
        }
      }

      downSamplingVoxel(pl_lc, 0.1);
      smp->plptr->reserve(pl_lc.size());
      for (PointType & pp : pl_lc.points)
        smp->plptr->push_back(pp);
      keyframes_tem->push_back(std::move(smp));

      for (int j = 0; j < win_size_; j++)
      {
        plbuf.pop_front();
        xxbuf.pop_front();
      }
    }

    cout << "Generating BTC descriptors..." << "\n";

    int subsize = keyframes_tem->size();
    for (int i = 0; i + acsize < subsize && slamOk(); i += mgsize)
    {
      int up = i + acsize;
      pl_btc->clear();
      ImuState & xc = keyframes_tem->at(up - 1)->x0;
      for (int j = i; j < up; j++)
      {
        ImuState & xj = keyframes_tem->at(j)->x0;
        Eigen::Vector3d delta_p = xc.R.transpose() * (xj.p - xc.p);
        Eigen::Matrix3d delta_R = xc.R.transpose() * xj.R;
        pcl::PointXYZI pp;
        for (PointType ap : keyframes_tem->at(j)->plptr->points)
        {
          Eigen::Vector3d v3(ap.x, ap.y, ap.z);
          v3 = delta_R * v3 + delta_p;
          pp.x = v3[0];
          pp.y = v3[1];
          pp.z = v3[2];
          pl_btc->push_back(pp);
        }
      }

      vector<STD> stds_vec;
      std_manager_raw->generateStdescs(pl_btc, stds_vec, keyframes_tem->at(up - 1)->id);
      std_manager_raw->addStdescs(stds_vec);
    }
    std_manager_raw->config_setting_.skip_near_num_ =
      -(std_manager_raw->plane_cloud_vec_.size() + 10);

    cout << "Read " << fname << " done." << "\n\n";
  }

  vector<int> ids_all;
  for (int fn = 0; fn < fnames.size() && slamOk(); fn++)
    ids_all.push_back(fn);

  // gtsam::Values initial;
  // gtsam::NonlinearFactorGraph graph;
  // vector<int> ids_cnct, stepsizes;
  // Eigen::Matrix<double, 6, 1> v6_init;
  // v6_init << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
  // gtsam::noiseModel::Diagonal::shared_ptr odom_noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(v6_init));
  // buildGraph(initial, graph, ids_all.back(), edges, odom_noise, ids_cnct, stepsizes, 1);

  // gtsam::ISAM2Params parameters;
  // parameters.relinearizeThreshold = 0.01;
  // parameters.relinearizeSkip = 1;
  // gtsam::ISAM2 isam(parameters);
  // isam.update(graph, initial);

  // for(int i=0; i<5; i++) isam.update();
  // gtsam::Values results = isam.calculateEstimate();
  // int resultsize = results.size();
  // int idsize = ids_cnct.size();
  // for(int ii=0; ii<idsize; ii++)
  // {
  //   int tip = ids_cnct[ii];
  //   for(int j=stepsizes[ii]; j<stepsizes[ii+1]; j++)
  //   {
  //     int ord = j - stepsizes[ii];
  //     multimap_scan_poses_[tip]->at(ord)->setState(results.at(j).cast<gtsam::Pose3>());
  //   }
  // }
  // for(int ii=0; ii<idsize; ii++)
  // {
  //   int tip = ids_cnct[ii];
  //   for(Keyframe *kf: *multimap_keyframes_[tip])
  //     kf->x0 = multimap_scan_poses_[tip]->at(kf->id)->x;
  // }

  VisualPublisher visual;
  visual.pubGlobalPath(multimap_scan_poses_, CloudId::PrevPath, ids_all);
  visual.pubGlobalmap(multimap_keyframes_, ids_all, CloudId::Pmap);

  printf("All the maps are loaded\n");
}
